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

export function mapSaveBlockedReason(session: SessionEvent['data'] | null): string {
  if (!session) return '等待连接'
  const liveExplore = (session.product === 'explore' || session.runtime_mode === 'explore') && session.explore_route === 'live'
  const isMap = session.product === 'map' || session.runtime_mode === 'map' || session.mode === 'mapping'
  if (!isMap && !liveExplore) return '请先启动建图模式'
  if (session.map_save_supported !== true) return '当前建图服务不支持保存'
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
    detail: '当前导航会话已加载此地图，定位与路线预览请在导航页查看。',
  }
  if (!map) return { label: '读取中', detail: '正在读取地图状态。' }
  if (mapIsActivationReady(map)) return {
    label: '导航数据齐全',
    detail: '保存点云已就绪，加载后仍需完成定位与路线预览。',
  }
  if (!map.has_pcd) return { label: '数据不完整', detail: '缺少保存点云，暂不能加载此地图。' }
  return {
    label: '仅可查看',
    detail: map.activation_blockers?.[0] || '地图服务尚未允许加载此地图导航。',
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
    return `等待 Product ${targetProduct}，当前为 ${session.product || 'unknown'}`
  }
  if (mapName && session.active_map !== mapName) {
    return `等待地图 ${mapName}，当前为 ${session.active_map || '未加载'}`
  }
  if (targetProduct === 'map' && session.mode !== 'mapping') return '等待建图会话启动'
  if (targetProduct === 'explore' && session.mode !== 'exploring') return '等待探索会话启动'
  const expectsSavedMap = SAVED_MAP_PRODUCTS.has(targetProduct)
    || (targetProduct === 'explore' && Boolean(mapName?.trim()))
  if (expectsSavedMap) {
    if (!session.map_has_pcd) return '等待保存地图就绪'
    if (!session.localizer_ready) return '等待定位器就绪'
    if (session.pose_fresh !== true) return '等待新鲜定位数据'
  }
  if (targetProduct === 'explore' && !mapName?.trim() && session.active_map) {
    return '等待实时探索会话启动'
  }
  return '等待运行时就绪'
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
  let lastState = '等待运行时响应'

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
          lastState = '等待导航输入链路就绪'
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

  throw new Error(`产品模式切换未就绪：${lastState}`)
}
