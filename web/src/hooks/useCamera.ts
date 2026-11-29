import { useEffect, useRef, useState, useCallback } from 'react'

export interface CameraState {
  imgSrc: string | null
  connected: boolean
  lastFrameAt: number | null
  frameCount: number
  error: string | null
  reconnect: () => void
}

export function useCamera(url: string = '/ws/camera'): CameraState {
  const [imgSrc, setImgSrc] = useState<string | null>(null)
  const [connected, setConnected] = useState(false)
  const [lastFrameAt, setLastFrameAt] = useState<number | null>(null)
  const [frameCount, setFrameCount] = useState(0)
  const [error, setError] = useState<string | null>(null)
  const wsRef = useRef<WebSocket | null>(null)
  const reconnectTimer = useRef<ReturnType<typeof setTimeout> | null>(null)
  const mountedRef = useRef(true)
  const connectRef = useRef<() => void>(() => {})
  const prevBlobRef = useRef<string | null>(null)
  const frameReceivedAt = useRef(0)

  const connect = useCallback(() => {
    if (!mountedRef.current) return
    if (wsRef.current) {
      wsRef.current.close()
      wsRef.current = null
    }
    setConnected(false)
    setImgSrc(null)
    setLastFrameAt(null)
    frameReceivedAt.current = 0
    if (prevBlobRef.current) {
      URL.revokeObjectURL(prevBlobRef.current)
      prevBlobRef.current = null
    }

    // An empty URL keeps a hidden preview or a WHEP consumer idle,
    // without opening an unnecessary camera WebSocket.
    if (!url) {
      setError(null)
      return
    }

    // Build absolute ws URL from current location + path
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:'
    const wsUrl = `${protocol}//${window.location.host}${url}`

    const ws = new WebSocket(wsUrl)
    ws.binaryType = 'blob'
    wsRef.current = ws
    let decoding = false

    ws.onopen = () => {
      if (!mountedRef.current || wsRef.current !== ws) return
      setConnected(true)
      setError(null)
    }

    ws.onmessage = (e: MessageEvent) => {
      if (!mountedRef.current || wsRef.current !== ws) return
      if (e.data instanceof Blob && !decoding) {
        // Decode before swapping so the previous image stays visible. Drop
        // intermediate frames while decoding instead of queueing stale video.
        decoding = true
        const receivedAt = Date.now()
        const objectUrl = URL.createObjectURL(e.data)
        const frame = new Image()
        frame.src = objectUrl
        void frame.decode().then(() => {
          if (!mountedRef.current || wsRef.current !== ws) {
            URL.revokeObjectURL(objectUrl)
            return
          }
          const previous = prevBlobRef.current
          prevBlobRef.current = objectUrl
          setImgSrc(objectUrl)
          setLastFrameAt(receivedAt)
          frameReceivedAt.current = receivedAt
          setFrameCount(n => n + 1)
          if (previous) URL.revokeObjectURL(previous)
        }).catch(() => URL.revokeObjectURL(objectUrl))
          .finally(() => { decoding = false })
      }
      // JSON frames (e.g. ping/control echo) — ignore
    }

    ws.onclose = () => {
      if (!mountedRef.current || wsRef.current !== ws) return
      wsRef.current = null
      setConnected(false)
      setImgSrc(null)
      reconnectTimer.current = setTimeout(() => {
        if (mountedRef.current) connectRef.current()
      }, 3000)
    }

    ws.onerror = () => {
      if (mountedRef.current && wsRef.current === ws) setError('socket')
      ws.close()
    }
  }, [url])

  useEffect(() => {
    connectRef.current = connect
  }, [connect])

  const reconnect = useCallback(() => {
    if (reconnectTimer.current) clearTimeout(reconnectTimer.current)
    setError(null)
    connect()
  }, [connect])

  useEffect(() => {
    mountedRef.current = true
    const connectTimer = setTimeout(connect, 0)
    const freshnessTimer = url ? setInterval(() => {
      if (frameReceivedAt.current > 0 && Date.now() - frameReceivedAt.current > 3000) setImgSrc(null)
    }, 1000) : undefined
    return () => {
      clearTimeout(connectTimer)
      clearInterval(freshnessTimer)
      mountedRef.current = false
      if (reconnectTimer.current) clearTimeout(reconnectTimer.current)
      if (wsRef.current) {
        wsRef.current.close()
        wsRef.current = null
      }
      if (prevBlobRef.current) {
        URL.revokeObjectURL(prevBlobRef.current)
      }
    }
  }, [connect, url])

  return { imgSrc, connected, lastFrameAt, frameCount, error, reconnect }
}
