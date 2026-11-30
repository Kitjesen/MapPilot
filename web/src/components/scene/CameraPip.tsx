import { memo, useEffect, useRef, type RefObject } from 'react'
import { Maximize2, Minimize2 } from 'lucide-react'
import type { AgentTaskStatusResponse, SSEState } from '../../types'
import { useCamera } from '../../hooks/useCamera'
import { useWHEP } from '../../hooks/useWHEP'
import { useVideoFrame } from '../../hooks/useVideoFrame'
import { useVideoDecodeRate } from '../../hooks/useVideoDecodeRate'
import { useRotatedVideoLayout } from '../../hooks/useRotatedVideoLayout'
import { deriveSceneTarget } from '../../services/sceneTarget'
import { CameraTargetOverlay } from '../CameraTargetOverlay'
import styles from '../SceneView.module.css'

export interface CameraPipState {
  hasFrame: boolean
  lastFrameAt: number | null
}

export interface CameraPipProps {
  visible: boolean
  connected: boolean
  expanded: boolean
  hasPendingGoal: boolean
  instructionStatus?: AgentTaskStatusResponse | null
  sseState: SSEState
  localNowS: number
  toggleRef: RefObject<HTMLButtonElement | null>
  onToggleExpand: () => void
  onCollapseExpand: () => void
  onStateChange: (state: CameraPipState) => void
}

function isDebugMode(): boolean {
  return typeof window !== 'undefined'
    && typeof URLSearchParams !== 'undefined'
    && new URLSearchParams(window.location?.search ?? '').get('debug') === '1'
}

export const CameraPip = memo(function CameraPip({
  visible,
  connected,
  expanded,
  hasPendingGoal,
  instructionStatus,
  sseState,
  localNowS,
  toggleRef,
  onToggleExpand,
  onCollapseExpand,
  onStateChange,
}: CameraPipProps) {
  const debugMode = isDebugMode()
  const whep = useWHEP('/api/v1/webrtc/whep', 'cam', visible && connected)
  const whepConnected = whep.connected
  const whepReconnect = whep.reconnect
  const whepRotationDegrees = whep.rotationDegrees
  const whepStream = whep.stream
  const cameraMediaRef = useRef<HTMLDivElement>(null)
  const cameraVideoRef = useRef<HTMLVideoElement>(null)

  const cameraVideoFrame = useVideoFrame(
    cameraVideoRef,
    whepStream,
    visible && connected && whepConnected,
  )
  const cameraVideoFps = useVideoDecodeRate(
    cameraVideoRef,
    whepStream,
    debugMode && visible && connected && whepConnected,
  )
  const cameraVideoLayout = useRotatedVideoLayout(
    cameraMediaRef,
    cameraVideoRef,
    whepRotationDegrees,
    whepStream != null,
  )
  const useWebRTCCamera = whepConnected && cameraVideoFrame.hasFrame && cameraVideoLayout.ready
  const { imgSrc, connected: jpegConnected, lastFrameAt } = useCamera(
    visible && !useWebRTCCamera ? '/ws/camera' : '',
  )
  const jpegRecovered = jpegConnected && imgSrc != null
    && lastFrameAt != null && localNowS * 1000 - lastFrameAt < 3000
  const hasFrame = useWebRTCCamera || jpegRecovered
  const effectiveLastFrameAt = useWebRTCCamera ? cameraVideoFrame.lastFrameAt : lastFrameAt
  const latestFrameAtRef = useRef<number | null>(null)
  const cameraPipRecovered = connected && hasFrame
  const sceneTarget = deriveSceneTarget({
    task: instructionStatus,
    sseState,
    nowS: localNowS,
    cameraLive: cameraPipRecovered,
  })

  useEffect(() => {
    if (cameraVideoFrame.stalled && whepConnected) whepReconnect()
  }, [cameraVideoFrame.stalled, whepConnected, whepReconnect])

  useEffect(() => {
    if (!visible) {
      latestFrameAtRef.current = null
      onStateChange({ hasFrame: false, lastFrameAt: null })
      return
    }
    if (effectiveLastFrameAt !== null) latestFrameAtRef.current = effectiveLastFrameAt
    onStateChange({
      hasFrame,
      lastFrameAt: effectiveLastFrameAt ?? (hasFrame ? null : latestFrameAtRef.current),
    })
  }, [effectiveLastFrameAt, hasFrame, onStateChange, visible])

  useEffect(() => () => {
    onStateChange({ hasFrame: false, lastFrameAt: null })
  }, [onStateChange])

  useEffect(() => {
    if (!expanded || !hasFrame) return
    const close = (event: KeyboardEvent) => {
      if (event.key !== 'Escape' || event.defaultPrevented) return
      if (document.querySelector('dialog[open]:not([data-non-blocking]), [role="dialog"][aria-modal="true"]')) return
      const target = event.target as HTMLElement | null
      if (target && (['INPUT', 'TEXTAREA', 'SELECT'].includes(target.tagName) || target.isContentEditable)) return
      event.preventDefault()
      event.stopPropagation()
      onCollapseExpand()
      toggleRef.current?.focus()
    }
    document.addEventListener('keydown', close)
    return () => document.removeEventListener('keydown', close)
  }, [expanded, hasFrame, onCollapseExpand, toggleRef])

  if (!visible) return null

  return (
    <div
      className={`${styles.cameraPip} ${expanded && hasFrame ? styles.cameraPipExpanded : ''} ${hasPendingGoal ? styles.cameraPipWithGoal : ''} ${!hasFrame ? styles.cameraDockEmpty : ''}`}
      aria-label="相机实时画面"
      aria-hidden={!hasFrame}
      onPointerDown={event => event.stopPropagation()}
    >
      {hasFrame && (
        <div className={styles.cameraPipHeader}>
          <button
            type="button"
            onClick={onToggleExpand}
            aria-label={expanded ? '还原相机' : '放大相机'}
            title={expanded ? '还原相机' : '放大相机'}
            aria-pressed={expanded}
          >
            {expanded ? <Minimize2 size={17} /> : <Maximize2 size={17} />}
          </button>
        </div>
      )}
      {whepStream || (jpegRecovered && imgSrc) ? (
        <div ref={cameraMediaRef} className={styles.cameraPipMedia}>
          {whepStream && (
            <video
              ref={cameraVideoRef}
              className={`${styles.cameraPipImg} ${!useWebRTCCamera ? styles.cameraPipVideoPending : ''}`}
              style={cameraVideoLayout.style}
              autoPlay muted playsInline
            />
          )}
          {!useWebRTCCamera && jpegRecovered && imgSrc ? (
            <img src={imgSrc} className={styles.cameraPipImg} alt="机器人相机实时画面" draggable={false} />
          ) : null}
          {debugMode && useWebRTCCamera && cameraVideoFps !== null && Number.isFinite(cameraVideoFps) ? (
            <span className={styles.cameraDecodeFps}>{cameraVideoFps.toFixed(1)} fps</span>
          ) : null}
        </div>
      ) : null}
      <CameraTargetOverlay target={sceneTarget} />
    </div>
  )
})

export default CameraPip
