import { useCallback, useEffect, useState } from 'react'
import { fetchGlassBarriers, type GlassBarrierMap } from '../services/glassBarriers.ts'

export function useGlassBarriers(name: string | undefined, epoch?: number | null) {
  const [nonce, setNonce] = useState(0)
  const key = `${name}:${epoch ?? ''}:${nonce}`
  const [state, setState] = useState<{ key?: string; map?: GlassBarrierMap; error?: string }>({})
  const refresh = useCallback(() => setNonce(value => value + 1), [])
  useEffect(() => {
    if (!name) return
    const controller = new AbortController()
    let active = true
    void fetchGlassBarriers(name, controller.signal).then(map => {
      if (!active) return
      if (epoch != null && map.content_epoch > 0 && map.content_epoch !== epoch) {
        setState({ key, error: '地图已更新，请刷新。' })
      } else {
        setState({ key, map })
      }
    }, cause => {
      if (active) setState({ key, error: cause instanceof Error ? cause.message : String(cause) })
    })
    return () => { active = false; controller.abort() }
  }, [name, epoch, key])
  return name && state.key === key ? { ...state, refresh } : { refresh }
}
