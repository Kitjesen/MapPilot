import { useEffect, useState } from 'react'

import {
  decodeKeyframeMapFrame,
  type KeyframeChunkFrame,
  type KeyframeMapFrame,
  type PoseGraphTableFrame,
} from '../workers/keyframeMapCodec.ts'

export interface KeyframeMapStream {
  subscribe(listener: (frame: KeyframeMapFrame) => void): () => void
  getSnapshot(): { chunks: KeyframeChunkFrame[]; poseTable: PoseGraphTableFrame | null }
  hasChunks(): boolean
}

function createKeyframeMapStream(): KeyframeMapStream & {
  push(frame: KeyframeMapFrame): void
  reset(): void
} {
  let sessionEpoch: number | null = null
  const chunks = new Map<number, KeyframeChunkFrame>()
  let poseTable: PoseGraphTableFrame | null = null
  const listeners = new Set<(frame: KeyframeMapFrame) => void>()

  return {
    push(frame: KeyframeMapFrame) {
      if (sessionEpoch !== null && sessionEpoch !== frame.sessionEpoch) {
        chunks.clear()
        poseTable = null
      }
      sessionEpoch = frame.sessionEpoch
      if (frame.kind === 'chunk') {
        chunks.set(frame.kfId, frame)
      } else {
        poseTable = frame
      }
      for (const listener of listeners) listener(frame)
    },
    reset() {
      sessionEpoch = null
      chunks.clear()
      poseTable = null
    },
    subscribe(listener) {
      listeners.add(listener)
      return () => {
        listeners.delete(listener)
      }
    },
    getSnapshot() {
      return {
        chunks: Array.from(chunks.values()),
        poseTable,
      }
    },
    hasChunks() {
      return chunks.size > 0
    },
  }
}

/**
 * Connects to `/ws/map_keyframes` while global mapping is displayed, streaming
 * immutable `KFC1` keyframe chunks once and `PGT1` pose tables for < 1 ms GPU
 * deformation in `Scene3D`. Falls back cleanly when unavailable (`active = false`).
 */
export function useKeyframeMap(enabled: boolean): {
  stream: KeyframeMapStream | null
  active: boolean
} {
  const [stream] = useState(createKeyframeMapStream)
  const [active, setActive] = useState(false)

  useEffect(() => {
    if (!enabled || typeof window === 'undefined' || typeof WebSocket === 'undefined') {
      stream.reset()
      setActive(false)
      return
    }

    let cancelled = false
    let ws: WebSocket | null = null
    let reconnectTimer: ReturnType<typeof setTimeout> | null = null
    let attempt = 0

    const connect = () => {
      if (cancelled) return
      const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:'
      try {
        ws = new WebSocket(`${proto}//${window.location.host}/ws/map_keyframes`)
        ws.binaryType = 'arraybuffer'
      } catch {
        return
      }
      ws.onopen = () => {
        attempt = 0
      }
      ws.onmessage = ev => {
        if (cancelled || !(ev.data instanceof ArrayBuffer)) return
        const decoded = decodeKeyframeMapFrame(ev.data)
        if (!decoded) return
        stream.push(decoded)
        const nowActive = stream.hasChunks()
        setActive(prev => (prev === nowActive ? prev : nowActive))
      }
      ws.onclose = () => {
        if (cancelled) return
        const delayMs = Math.min(8000, 1000 * 2 ** Math.min(attempt, 3))
        attempt += 1
        reconnectTimer = setTimeout(connect, delayMs)
      }
      ws.onerror = () => {
        try {
          ws?.close()
        } catch {
          // ignore close errors during teardown
        }
      }
    }

    connect()
    return () => {
      cancelled = true
      if (reconnectTimer !== null) clearTimeout(reconnectTimer)
      try {
        ws?.close()
      } catch {
        // ignore close errors during teardown
      }
      stream.reset()
      setActive(false)
    }
  }, [enabled, stream])

  return { stream: enabled ? stream : null, active: enabled && active }
}
