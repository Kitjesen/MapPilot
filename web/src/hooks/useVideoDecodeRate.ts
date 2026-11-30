import { useEffect, useState, type RefObject } from 'react'

/** Return the browser's observed decoded-frame rate, averaged over one second. */
export function useVideoDecodeRate(
  videoRef: RefObject<HTMLVideoElement | null>,
  stream: MediaStream | null,
  enabled = true,
): number | null {
  const [sample, setSample] = useState<{ stream: MediaStream; fps: number } | null>(null)

  useEffect(() => {
    const video = videoRef.current
    if (!video || !stream || !enabled) {
      return
    }

    let active = true
    let callbackId: number | null = null
    let windowStart = performance.now()
    let frameCount = 0

    const observe = (now: number) => {
      if (!active) return
      frameCount += 1
      const elapsed = now - windowStart
      if (elapsed >= 1000) {
        setSample({ stream, fps: (frameCount * 1000) / elapsed })
        frameCount = 0
        windowStart = now
      }
      callbackId = video.requestVideoFrameCallback(observe)
    }

    if (typeof video.requestVideoFrameCallback !== 'function') {
      return () => {
        active = false
      }
    }

    callbackId = video.requestVideoFrameCallback(observe)
    return () => {
      active = false
      setSample(null)
      if (callbackId !== null) video.cancelVideoFrameCallback(callbackId)
    }
  }, [enabled, stream, videoRef])

  return enabled && sample?.stream === stream ? sample.fps : null
}
