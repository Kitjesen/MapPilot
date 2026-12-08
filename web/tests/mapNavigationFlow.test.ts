import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'

import {
  mapIsActivationReady,
  mapUseStatus,
  mapSaveBlockedReason,
  navigationGoalQueueReady,
  navigationRuntimeReady,
  navigationSessionReady,
  productReady,
  productTransitionDetail,
  resolveNavigationTargetMapName,
  waitForProductReady,
} from '../src/services/mapReadiness.ts'

const originalFetch = globalThis.fetch

test.afterEach(() => {
  globalThis.fetch = originalFetch
})

const source = readFileSync(
  new URL('../src/components/MapView.tsx', import.meta.url),
  'utf8',
)
const apiSource = readFileSync(
  new URL('../src/services/api.ts', import.meta.url),
  'utf8',
)
const sceneSource = readFileSync(
  new URL('../src/components/SceneView.tsx', import.meta.url),
  'utf8',
)
const drawerSource = readFileSync(
  new URL('../src/components/scene/SceneToolsDrawer.tsx', import.meta.url),
  'utf8',
)
const formatSource = readFileSync(
  new URL('../src/components/scene/sceneFormat.ts', import.meta.url),
  'utf8',
)

test('map status separates viewable geometry, loadable data and an already-loaded navigation map', () => {
  const ready = { name: 'demo', has_pcd: true, has_octomap: false, can_activate: true, is_active: false }
  const blocked = { ...ready, can_activate: false, activation_blockers: ['保存尚未完成'] }
  assert.equal(mapUseStatus(undefined).label, '读取中')
  assert.equal(mapUseStatus({ ...ready, has_pcd: false, can_activate: false }).label, '地图未就绪')
  assert.equal(mapUseStatus(ready).label, '地图就绪')
  assert.equal(mapUseStatus(ready).detail, '导航数据齐全')
  assert.deepEqual(mapUseStatus(blocked), { label: '地图未就绪', detail: '保存尚未完成' })
  assert.equal(mapUseStatus({ ...blocked, activation_blockers: [] }).detail, '地图未就绪')
  assert.equal(mapUseStatus(ready, true).label, '已加载到导航')
  assert.equal(mapUseStatus(ready, true).detail, '当前导航地图')
  assert.match(source, /mapUseStatus\(selectedInfo, selectedNavigationMap\)/)
  assert.match(source, /地图状态：\$\{selectedIcon.label\}/)
  assert.doesNotMatch(source, /点云预览·仅定位/)
})

test('map saving is offered only for the active mapping or live-explore mode', () => {
  const mapping = { product: 'map', map_save_supported: true } as Parameters<typeof mapSaveBlockedReason>[0]
  assert.equal(mapSaveBlockedReason(mapping), '')
  assert.equal(mapSaveBlockedReason({ ...mapping, product: 'explore', explore_route: 'live' } as never), '')
  assert.equal(mapSaveBlockedReason({ ...mapping, product: 'explore', explore_route: 'map' } as never), '请先启动建图模式')
  assert.equal(mapSaveBlockedReason(null), '等待连接')
  assert.equal(mapSaveBlockedReason({ ...mapping, product: 'teleop_avoid' } as never), '请先启动建图模式')
  assert.equal(mapSaveBlockedReason({ ...mapping, product: 'nav' } as never), '请先启动建图模式')
  assert.equal(mapSaveBlockedReason({ ...mapping, map_save_supported: false } as never), '不支持保存')
})
test('scene map-list failures retain prior maps and never claim an empty library', () => {
  const loaderStart = sceneSource.indexOf('const loadMaps = useCallback(')
  const loaderEnd = sceneSource.indexOf('}, [])', loaderStart)
  const loader = sceneSource.slice(loaderStart, loaderEnd)
  assert.match(loader, /setMapListStatus\('loading'\)/)
  assert.match(loader, /setMaps\(await api\.fetchMaps\(\)\);\s*setMapListStatus\('ready'\)/)
  const failedRead = loader.slice(loader.indexOf('catch'), loader.indexOf('finally'))
  assert.match(failedRead, /setMapListStatus\('error'\)/)
  assert.doesNotMatch(failedRead, /setMaps|setRelocMap|setSavedMapCloud/)
  assert.match(drawerSource, /mapListStatus === 'ready' && maps\.length === 0/)
  assert.match(drawerSource, /mapListStatus === 'ready' && !mapSaves\.loading && !mapSaves\.error && mapEntries\.length === 0/)
  assert.doesNotMatch(drawerSource, /\{maps\.length === 0 &&/)
  assert.match(drawerSource, /onClick=\{\(\) => void onLoadMaps\(\)\}[^>]*><RefreshCw size=\{13\} \/> 重试/)
})

test('map library opens the active navigation map in Scene without another readiness transaction', () => {
  assert.match(source, /const selectedNavigationMap = selectedMap !== null && session !== null\s*&& navigationGoalQueueReady\(session, selectedMap\)/)
  assert.match(source, /!observe && !editing && selectedNavigationMap && <button[^>]*\s*onClick=\{onReturnLive\}><Navigation size=\{16\} \/>返回\{returnLabel\}/)
  assert.doesNotMatch(source, /fetchSession|fetchNavigationStatus|goal_admission|检查就绪/)
  assert.doesNotMatch(source, /onActivate|激活地图/)
  assert.doesNotMatch(apiSource, /activateMap|\/api\/v1\/map\/activate/)
})

test('saved-map previews cannot pick or submit navigation goals outside Scene', () => {
  const gallery = readFileSync(new URL('../src/components/MapGallery.tsx', import.meta.url), 'utf8')
  assert.match(source, /<MapGallery[\s\S]*?selectedMap=\{selectedMap\}/)
  assert.match(gallery, /useSavedCloud\(current\?\.name, current\?\.map\?\.content_epoch/)
  assert.doesNotMatch(gallery, /\bonPick\s*=|api\.(navigate|setGoal|sendCommand)/)
  const cloudReader = readFileSync(new URL('../src/hooks/useSavedCloud.ts', import.meta.url), 'utf8')
  assert.match(cloudReader, /fetchMapPreview\(name, epoch, abort.signal\)/)
  assert.doesNotMatch(source, /onPick|pickedPoint|confirmPickedGoal|goalPickingMap|发送目标/)
  const apiCalls = [...source.matchAll(/api\.(\w+)\(/g)].map(match => match[1])
  assert.deepEqual([...new Set(apiCalls)].sort(), [
    'deleteMap', 'fetchAppCapabilities', 'fetchMaps', 'renameMap', 'saveMap', 'waitForMapSaveOperation',
  ])
})

test('map page uses the map-list can_activate gate and requires saved PCD', () => {
  const listedMap = {
    name: 'go2_ground_check_20260915_160301',
    has_pcd: true,
    has_octomap: false,
    can_activate: true,
    state: 'READY',
    is_active: false,
  }
  assert.equal(mapIsActivationReady(listedMap), true)
  assert.equal(mapIsActivationReady({ ...listedMap, has_pcd: false }), false)
  assert.equal(mapIsActivationReady({ ...listedMap, can_activate: false }), false)
  assert.match(source, /!observe && !editing && selectedMap && selectedInfo && mapIsActivationReady\(selectedInfo\) && !selectedNavigationMap/)
  assert.match(source, /disabled=\{!productSwitchAllowed\}/)
  assert.match(source, /if \(target\.action === 'map'\) onResumeMap\?\.\(target\.name, pose\)/)
  assert.match(source, /else if \(target\.action === 'explore'\) onExploreMap\?\.\(target\.name, pose\)/)
  assert.match(source, /else onUseMap\(target\.name, pose\)/)
  assert.match(source, /加载此图进入导航/)
  assert.doesNotMatch(productTransitionDetail({ product: 'teleop_avoid' } as never, 'nav', 'demo'), /Product|unknown/)
  assert.equal(productTransitionDetail({ product: 'nav', active_map: 'demo', map_has_pcd: false } as never, 'nav', 'demo'), '地图未就绪')
  assert.equal(productTransitionDetail({ product: 'nav', active_map: 'demo', map_has_pcd: true, localizer_ready: false } as never, 'nav', 'demo'), '定位未就绪')
  assert.match(drawerSource, /saveStatus\.state === 'saved' && !observe && onNavigateMap/)
  assert.match(drawerSource, /立即导航/)
})

test('navigation session must match the map and have live localization', () => {
  const base = {
    mode: 'navigating' as const,
    env: 'real' as const,
    product: 'nav' as const,
    active_map: 'demo',
    saved_active_map: 'demo',
    map_has_pcd: true,
    map_has_octomap: false,
    since: 1,
    icp_quality: 0.1,
    localizer_ready: true,
    pose_fresh: true,
    explorer_available: false,
  }

  assert.equal(navigationSessionReady(base, 'demo'), true)
  assert.equal(navigationSessionReady({ ...base, active_map: 'other' }, 'demo'), false)
  assert.equal(navigationSessionReady({ ...base, active_map: null, saved_active_map: 'demo' }, 'demo'), false)
  assert.equal(navigationSessionReady({ ...base, localizer_ready: false }, 'demo'), false)
  assert.equal(navigationSessionReady({ ...base, map_has_pcd: false }, 'demo'), false)
  assert.equal(navigationSessionReady({ ...base, product: null }, 'demo'), false)
  assert.equal(navigationSessionReady({ ...base, pose_fresh: undefined }, 'demo'), false)
  assert.equal(navigationSessionReady({ ...base, pose_fresh: null }, 'demo'), false)

  const navigation = { goal_admission: { state: 'ACCEPTING' } }
  assert.equal(navigationRuntimeReady(base, navigation as never, 'demo'), true)
  assert.equal(
    navigationRuntimeReady(
      base,
      { goal_admission: { state: 'BLOCKED' } } as never,
      'demo',
    ),
    false,
  )
})

test('goal queue readiness does not require the next pose sample', () => {
  const base = {
    mode: 'navigating' as const,
    env: 'real' as const,
    product: 'nav' as const,
    active_map: 'demo',
    saved_active_map: 'demo',
    map_has_pcd: true,
    map_has_octomap: false,
    since: 1,
    icp_quality: 0.1,
    localizer_ready: false,
    pose_fresh: false,
    explorer_available: false,
  }

  assert.equal(navigationGoalQueueReady(base, 'demo'), true)
  assert.equal(navigationGoalQueueReady({ ...base, active_map: 'other' }, 'demo'), false)
  assert.equal(navigationGoalQueueReady({ ...base, map_has_pcd: false }, 'demo'), false)
  assert.equal(navigationGoalQueueReady({ ...base, product: null }, 'demo'), false)
})

test('scene saved-map preview opens the independent viewer without switching Product', () => {
  const appSource = readFileSync(new URL('../src/App.tsx', import.meta.url), 'utf8')
  const viewerSource = readFileSync(new URL('../src/components/PointCloudViewer.tsx', import.meta.url), 'utf8')
  assert.match(drawerSource, /onPreview=\{onOpenSavedMap\}/)
  assert.match(appSource, /initialSelectedMap=\{selectedSavedMap\}/)
  assert.match(viewerSource, /fetchMapPreview\(name, contentEpoch, controller.signal\)/)
  assert.match(viewerSource, /\[mapName, contentEpoch, productSessionId, refreshToken,/)
  assert.doesNotMatch(viewerSource, /relocalize|navigateClick|activateMap|switchProduct/)
  assert.doesNotMatch(sceneSource, /waitForMapNavigationReady/)
  assert.doesNotMatch(sceneSource, /relocalize\(name,\s*0,\s*0,\s*0\)/)
})

test('navigation target map helper prefers an explicit selection', () => {
  assert.equal(resolveNavigationTargetMapName('active-map', 'selected-map'), 'selected-map')
  assert.equal(resolveNavigationTargetMapName(null, 'selected-map'), 'selected-map')
  assert.equal(resolveNavigationTargetMapName('active-map', ''), 'active-map')
  assert.equal(resolveNavigationTargetMapName(null, ''), null)
  assert.doesNotMatch(sceneSource, /activeMapName \?\? savedActiveMapName/)
})

test('map-backed Explore renders its active saved map while live Explore stays unbound', () => {
  const helper = formatSource.match(
    /function shouldShowSavedMapForProduct[\s\S]*?\n\}/,
  )?.[0] ?? ''

  assert.match(helper, /product\s*===\s*'explore'/)
  assert.match(sceneSource, /activeMapName\s*&&\s*shouldShowSavedMapForProduct\(currentProduct\)/)
  assert.match(sceneSource, /showSavedMapInScene\s*=\s*Boolean\(activeMapName\s*&&\s*shouldShowSavedMapForProduct\(currentProduct\)\)/)
})

test('Product readiness waits for the requested Product, map, and session state', () => {
  const navigationSession = {
    mode: 'navigating' as const,
    env: 'real' as const,
    product: 'nav' as const,
    active_map: 'demo',
    saved_active_map: 'old-map',
    map_has_pcd: true,
    map_has_octomap: true,
    since: 1,
    icp_quality: 0.1,
    localizer_ready: true,
    pose_fresh: true,
    explorer_available: false,
  }

  assert.equal(productReady(navigationSession, 'nav', 'demo'), true)
  assert.equal(productReady({ ...navigationSession, active_map: 'other' }, 'nav', 'demo'), false)
  assert.equal(productReady({ ...navigationSession, product: 'map' }, 'nav', 'demo'), false)
  assert.equal(productReady({
    ...navigationSession,
    mode: 'mapping',
    product: 'map',
    active_map: null,
    localizer_ready: false,
  }, 'map'), true)
})

test('Explore readiness follows whether the session uses a saved map', () => {
  const liveExplore = {
    mode: 'exploring' as const,
    env: 'real' as const,
    product: 'explore' as const,
    active_map: null,
    saved_active_map: 'old-map',
    map_has_pcd: false,
    map_has_octomap: false,
    since: 1,
    icp_quality: 0,
    localizer_ready: false,
    pose_fresh: true,
    explorer_available: true,
  }

  assert.equal(productReady(liveExplore, 'explore', null), true)
  assert.equal(productReady({ ...liveExplore, active_map: 'demo' }, 'explore', null), false)

  const savedMapExplore = {
    ...liveExplore,
    active_map: 'demo',
    map_has_pcd: true,
    map_has_octomap: true,
    localizer_ready: true,
    pose_fresh: true,
  }
  assert.equal(productReady(savedMapExplore, 'explore', 'demo'), true)
  assert.equal(productReady({ ...savedMapExplore, active_map: 'other' }, 'explore', 'demo'), false)
  assert.equal(productReady({ ...savedMapExplore, localizer_ready: false }, 'explore', 'demo'), false)
  assert.equal(productReady({ ...savedMapExplore, pose_fresh: false }, 'explore', 'demo'), false)
})

test('Product readiness polling survives the old runtime and returns the requested runtime', async () => {
  const ready = {
    mode: 'mapping' as const,
    env: 'real' as const,
    product: 'map' as const,
    active_map: null,
    saved_active_map: 'old-map',
    map_has_pcd: false,
    map_has_octomap: false,
    since: 2,
    icp_quality: 0,
    localizer_ready: false,
    pose_fresh: true,
    explorer_available: false,
  }
  let attempts = 0

  const result = await waitForProductReady('map', null, {
    fetchSession: async () => {
      attempts += 1
      return attempts === 1
        ? { ...ready, mode: 'navigating', product: 'nav' as const }
        : ready
    },
    intervalMs: 0,
    sleep: async () => undefined,
  })

  assert.equal(attempts, 2)
  assert.equal(result.product, 'map')
})

test('saved-map Products wait for native navigation readiness', async () => {
  const session = {
    mode: 'navigating' as const,
    env: 'real' as const,
    product: 'nav' as const,
    active_map: 'demo',
    saved_active_map: 'old-map',
    map_has_pcd: true,
    map_has_octomap: true,
    since: 1,
    icp_quality: 0.1,
    localizer_ready: true,
    pose_fresh: true,
    explorer_available: false,
  }
  let navigationAttempts = 0

  const result = await waitForProductReady('nav', 'demo', {
    fetchSession: async () => session,
    fetchNavigation: async () => {
      navigationAttempts += 1
      const ready = navigationAttempts > 1
      return { goal_admission: { state: ready ? 'ACCEPTING' : 'BLOCKED' } } as never
    },
    intervalMs: 0,
    sleep: async () => undefined,
  })

  assert.equal(navigationAttempts, 2)
  assert.equal(result.active_map, 'demo')
})

test('browser has no ProductControl command-copy entry point', () => {
  assert.doesNotMatch(sceneSource, /copyProductSwitchCommand|ProductControl 命令/)
  assert.doesNotMatch(apiSource, /prepareProductSwitch|copyProductSwitchCommand|runtime_switch/)
})

test('scene goal feedback reflects navigation readiness, not a browser switch state', () => {
  assert.doesNotMatch(sceneSource, /productSwitchInProgress|产品模式正在切换/)
  assert.match(sceneSource, /goalAdmission\.state === 'ACCEPTING'/)
})
