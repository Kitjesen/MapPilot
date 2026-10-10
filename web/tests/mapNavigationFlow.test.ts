import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'

import {
  mapIsActivationReady,
  mapSaveBlockedReason,
  navigationGoalQueueReady,
  navigationRuntimeReady,
  navigationSessionReady,
  productReady,
  resolveNavigationTargetMapName,
  waitForProductReady,
} from '../src/services/mapReadiness.ts'
import { sceneGoalHeight } from '../src/services/navigationPreview.ts'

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

test('map saving is offered only for the active mapping Product', () => {
  const mapping = { product: 'map', map_save_supported: true } as Parameters<typeof mapSaveBlockedReason>[0]
  assert.equal(mapSaveBlockedReason(mapping), '')
  assert.equal(mapSaveBlockedReason(null), '等待连接')
  assert.equal(mapSaveBlockedReason({ ...mapping, product: 'teleop_avoid' } as never), '请先启动建图模式')
  assert.equal(mapSaveBlockedReason({ ...mapping, product: 'nav' } as never), '请先启动建图模式')
  assert.equal(mapSaveBlockedReason({ ...mapping, map_save_supported: false } as never), '当前建图服务不支持保存')
})
test('scene map-list failures retain prior maps and never claim an empty library', () => {
  const loaderStart = sceneSource.indexOf('const loadMaps = useCallback(')
  const loaderEnd = sceneSource.indexOf('}, [])', loaderStart)
  const loader = sceneSource.slice(loaderStart, loaderEnd)
  assert.match(loader, /setMapListStatus\('loading'\)/)
  assert.match(loader, /setMaps\(data\)\s+setMapListStatus\('ready'\)/)
  const failedRead = loader.slice(loader.indexOf('catch'), loader.indexOf('finally'))
  assert.match(failedRead, /setMapListStatus\('error'\)/)
  assert.doesNotMatch(failedRead, /setMaps|setRelocMap|setSavedMapCloud/)
  assert.equal((sceneSource.match(/mapListStatus === 'ready' && maps.length === 0/g) ?? []).length, 2)
  assert.doesNotMatch(sceneSource, /\{maps.length === 0 &&/)
  assert.equal((sceneSource.match(/地图列表读取失败，以下为上次读取的地图/g) ?? []).length, 2)
  assert.match(sceneSource, /onClick=\{\(\) => void loadMaps\(\)\}[^>]*><RefreshCw size=\{13\} \/> 重试/)
})

test('map page navigates only when the current Product is ready', () => {
  assert.match(source, /onNavigate/)
  assert.match(source, /ensureNavigationSession\(name\)/)
  assert.match(source, /selectedMapActive/)
  assert.match(source, /等待定位/)
  assert.doesNotMatch(source, /onActivate|激活地图/)
  assert.doesNotMatch(apiSource, /activateMap|\/api\/v1\/map\/activate/)
})

test('map-point goal is gated behind the active-map goal queue contract', () => {
  const readinessCheck = source.indexOf('ensureNavigationSession')
  const goalDispatch = source.indexOf('api.navigateClick')

  assert.notEqual(readinessCheck, -1)
  assert.notEqual(goalDispatch, -1)
  assert.ok(readinessCheck < goalDispatch)
  assert.match(source, /navigationGoalQueueReady/)
  assert.doesNotMatch(source, /if \(!motionStartAllowed\)/)
})

test('map page uses the map-list can_activate gate and requires both artifacts', () => {
  const listedMap = {
    name: 'go2_ground_check_20260915_160301',
    has_pcd: true,
    has_octomap: true,
    can_activate: true,
    state: 'READY',
    is_active: false,
  }
  assert.equal(mapIsActivationReady(listedMap), true)
  assert.equal(mapIsActivationReady({ ...listedMap, has_pcd: false }), false)
  assert.equal(mapIsActivationReady({ ...listedMap, has_octomap: false }), false)
  assert.equal(mapIsActivationReady({ ...listedMap, can_activate: false }), false)
  assert.match(source, /mapIsActivationReady/)
})

test('map-point goals use body-reference height unless an explicit 3D height is entered', () => {
  assert.equal(sceneGoalHeight(0.42), 0.42)
  assert.equal(sceneGoalHeight(0.91), 0.91)
  assert.equal(sceneGoalHeight(0.42, 1.25), 1.25)
  assert.equal(sceneGoalHeight(0.42, 0), 0)
  assert.equal(sceneGoalHeight(null), null)

  const dispatchStart = source.indexOf('const confirmPickedGoal')
  const dispatchEnd = source.indexOf('const nameValidator', dispatchStart)
  const dispatch = source.slice(dispatchStart, dispatchEnd)
  assert.match(dispatch, /const goalZ = sceneGoalHeight\(bodyZ, explicitGoalZ \?\? undefined\)/)
  assert.match(dispatch, /if \(goalZ === null\)[\s\S]*?return/)
  assert.match(dispatch, /await ensureNavigationSession\(selectedMap\)[\s\S]*?api\.navigateClick/)
  assert.match(dispatch, /z: goalZ/)
  assert.doesNotMatch(dispatch, /pickedPoint\.z/)
})

test('map-point height input clears its explicit value and resets across map sessions', () => {
  assert.match(source, /if \(!event\.target\.value\.trim\(\)\) \{\s*setExplicitGoalZ\(null\)\s*return/)
  assert.match(source, /disabled=\{pickedGoalZ === null\}/)
  assert.match(source, /setPickedPoint\(null\)[\s\S]*?setExplicitGoalZ\(null\)[\s\S]*?\[selectedMap, session\?\.product_session_id\]/)
})

test('map cards show the first activation blocker and retain all blockers in details', () => {
  assert.match(source, /const activationBlockers = m\.activation_blockers \?\? \[\]/)
  assert.match(source, /无法用于导航：\{activationBlockers\[0\]\}/)
  assert.match(source, /activationBlockers\.map\(blocker => <p key=\{blocker\}>阻塞原因：\{blocker\}<\/p>\)/)
})

test('navigation session must match the map and have live localization', () => {
  const base = {
    mode: 'navigating' as const,
    env: 'real' as const,
    product: 'nav' as const,
    active_map: 'demo',
    saved_active_map: 'demo',
    map_has_pcd: true,
    map_has_octomap: true,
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
  assert.equal(navigationSessionReady({ ...base, map_has_octomap: false }, 'demo'), false)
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
    map_has_octomap: true,
    since: 1,
    icp_quality: 0.1,
    localizer_ready: false,
    pose_fresh: false,
    explorer_available: false,
  }

  assert.equal(navigationGoalQueueReady(base, 'demo'), true)
  assert.equal(navigationGoalQueueReady({ ...base, active_map: 'other' }, 'demo'), false)
  assert.equal(navigationGoalQueueReady({ ...base, map_has_octomap: false }, 'demo'), false)
  assert.equal(navigationGoalQueueReady({ ...base, product: null }, 'demo'), false)
})

test('scene saved-map preview opens the independent viewer without switching Product', () => {
  const appSource = readFileSync(new URL('../src/App.tsx', import.meta.url), 'utf8')
  const viewerSource = readFileSync(new URL('../src/components/PointCloudViewer.tsx', import.meta.url), 'utf8')
  assert.match(sceneSource, /onOpenSavedMap\(m.name\)/)
  assert.match(appSource, /initialSelectedMap=\{selectedSavedMap\}/)
  assert.match(viewerSource, /\/api\/v1\/maps\/\$\{encodeURIComponent\(name\)\}\/pcd/)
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
  const helper = sceneSource.match(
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
