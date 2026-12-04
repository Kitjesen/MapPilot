import type {
  MapInfo,
  NavigationStatusResponse,
  ProductName,
  SessionEvent,
} from '../types/index.ts'

const NAVIGATION_PRODUCTS = new Set<ProductName>([
  'teleop_avoid',
  'tracking',
  'nav',
  'inspection',
])

const SAVED_MAP_PRODUCTS = new Set<ProductName>([
  'tracking',
  'nav',
  'inspection',
])

export interface ProductWaitOptions {
  fetchSession: () => Promise<SessionEvent['data']>
  fetchNavigation?: () => Promise<NavigationStatusResponse>
  timeoutMs?: number
  intervalMs?: number
  sleep?: (delayMs: number) => Promise<void>
}

const MODE_LABELS: Record<ProductName, string> = {
  teleop: '纯遥控',
  teleop_avoid: '避障遥控',
  map: '建图',
  explore: '探索',
  nav: '导航',
  tracking: '跟人',
  inspection: '巡检',
}

export function mapSaveBlockedReason(session: SessionEvent['data'] | null): string {
  if (!session) return '等待连接'
  const liveExplore = (session.product === 'explore' || session.runtime_mode === 'explore') && session.explore_route === 'live'
  const isMap = session.product === 'map' || session.runtime_mode === 'map' || session.mode === 'mapping'
  if (!isMap && !liveExplore) return '请先启动建图模式'
  if (session.map_save_supported !== true) return '不支持保存'
  return ''
}

export function mapIsActivationReady(
  map: Pick<MapInfo, 'has_pcd' | 'can_activate'>,
): boolean {
  return map.has_pcd === true
    && map.can_activate === true
}

export function mapUseStatus(map: MapInfo | undefined, loadedForNavigation = false) {
  if (loadedForNavigation) return {
    label: '已加载到导航',
    detail: '当前导航地图',
  }
  if (!map) return { label: '读取中', detail: '读取地图中' }
  if (mapIsActivationReady(map)) return {
    label: '地图就绪',
    detail: '导航数据齐全',
  }
  if (!map.has_pcd) return { label: '地图未就绪', detail: '缺少点云' }
  return {
    label: '地图未就绪',
    detail: map.activation_blockers?.[0] || '地图未就绪',
  }
}

export function navigationSessionReady(
  session: SessionEvent['data'],
  mapName: string,
): boolean {
  return navigationGoalQueueReady(session, mapName)
    && session.localizer_ready === true
    && session.pose_fresh === true
}

/**
 * A saved-map goal may be queued before the next localization/pose sample.
 * Native navd keeps motion at zero until the missing input is fresh, so the
 * browser should not turn a temporary sensor gap into a goal-selection refusal.
 */
export function navigationGoalQueueReady(
  session: SessionEvent['data'],
  mapName: string,
): boolean {
  const activeMap = session.active_map ?? ''
  return session.mode === 'navigating'
    && session.product !== null
    && session.product !== undefined
    && NAVIGATION_PRODUCTS.has(session.product)
    && activeMap === mapName
    && session.map_has_pcd === true
}

export function navigationRuntimeReady(
  session: SessionEvent['data'],
  navigation: NavigationStatusResponse,
  mapName: string,
): boolean {
  return navigationSessionReady(session, mapName)
    && navigation.goal_admission.state === 'ACCEPTING'
}

export function resolveNavigationTargetMapName(
  activeMapName: string | null | undefined,
  selectedMapName: string | null | undefined,
): string | null {
  const selected = selectedMapName?.trim()
  if (selected) return selected
  const active = activeMapName?.trim()
  return active || null
}

export function productReady(
  session: SessionEvent['data'],
  targetProduct: ProductName,
  mapName?: string | null,
): boolean {
  if (session.product !== targetProduct) return false

  if (targetProduct === 'map') return session.mode === 'mapping'
  if (targetProduct === 'explore') {
    if (session.mode !== 'exploring') return false
    const expectedMap = mapName?.trim()
    if (!expectedMap) return !session.active_map
    return session.active_map === expectedMap
      && session.map_has_pcd === true
      && session.localizer_ready === true
      && session.pose_fresh === true
  }
  if (!SAVED_MAP_PRODUCTS.has(targetProduct)) return true

  const expectedMap = mapName?.trim()
  if (!expectedMap) return false
  return navigationSessionReady(session, expectedMap)
}

export function productTransitionDetail(
  session: SessionEvent['data'],
  targetProduct: ProductName,
  mapName?: string | null,
): string {
  if (session.product !== targetProduct) {
    return `切换${MODE_LABELS[targetProduct] ?? '模式'}中`
  }
  if (mapName && session.active_map !== mapName) {
    return `加载地图 ${mapName}`
  }
  if (targetProduct === 'map' && session.mode !== 'mapping') return '建图启动中'
  if (targetProduct === 'explore' && session.mode !== 'exploring') return '探索启动中'
  const expectsSavedMap = SAVED_MAP_PRODUCTS.has(targetProduct)
    || (targetProduct === 'explore' && Boolean(mapName?.trim()))
  if (expectsSavedMap) {
    if (!session.map_has_pcd) return '地图未就绪'
    if (!session.localizer_ready) return '定位未就绪'
    if (session.pose_fresh !== true) return '等待定位'
  }
  if (targetProduct === 'explore' && !mapName?.trim() && session.active_map) {
    return '探索启动中'
  }
  return '模式启动中'
}

export async function waitForProductReady(
  targetProduct: ProductName,
  mapName: string | null | undefined,
  options: ProductWaitOptions,
): Promise<SessionEvent['data']> {
  const timeoutMs = options.timeoutMs ?? 90_000
  const intervalMs = options.intervalMs ?? 1_000
  const sleep = options.sleep ?? (delayMs => new Promise(resolve => globalThis.setTimeout(resolve, delayMs)))
  const deadline = Date.now() + timeoutMs
  let lastState = '等待响应'

  while (Date.now() < deadline) {
    let session: SessionEvent['data']
    try {
      session = await options.fetchSession()
    } catch (error) {
      lastState = error instanceof Error ? error.message : String(error)
      await sleep(intervalMs)
      continue
    }

    if (productReady(session, targetProduct, mapName)) {
      if (SAVED_MAP_PRODUCTS.has(targetProduct) && options.fetchNavigation) {
        try {
          const navigation = await options.fetchNavigation()
          if (navigationRuntimeReady(session, navigation, mapName?.trim() ?? '')) {
            return session
          }
          lastState = '导航未就绪'
        } catch (error) {
          lastState = error instanceof Error ? error.message : String(error)
        }
      } else {
        return session
      }
    } else {
      lastState = productTransitionDetail(session, targetProduct, mapName)
    }
    await sleep(intervalMs)
  }

  throw new Error(`模式切换超时：${lastState}`)
}
