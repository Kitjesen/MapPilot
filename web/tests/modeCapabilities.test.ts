import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import { deriveModeCapabilities } from '../src/services/modeCapabilities.ts'
import { operatorReasonMessage } from '../src/services/navigationStatus.ts'

test('mode capability matrix cleanly separates manual, mapping, nav, follow, and explore', () => {
  // Pure teleop: auto-open teleop, no nav/route/reloc/follow/save/stop-task.
  assert.deepEqual(
    deriveModeCapabilities({ mode: 'teleop', activeMap: null, hasVisualServo: true }),
    {
      autoOpenTeleop: true,
      teleopIsTakeover: false,
      canPickSingleGoal: false,
      canDirectExplore: false,
      canUseRoutes: false,
      canFollow: false,
      canRelocalize: false,
      canSaveLiveMap: false,
      canStopTask: false,
    },
  )

  // Obstacle-avoiding standby: auto-open teleop + one-click follow, no nav/route/reloc.
  assert.deepEqual(
    deriveModeCapabilities({ mode: 'teleop_avoid', activeMap: null, hasVisualServo: true }),
    {
      autoOpenTeleop: true,
      teleopIsTakeover: false,
      canPickSingleGoal: false,
      canDirectExplore: false,
      canUseRoutes: false,
      canFollow: true,
      canRelocalize: false,
      canSaveLiveMap: false,
      canStopTask: false,
    },
  )

  // Mapping: auto-open teleop + save map + stop task, no nav/route/follow/reloc.
  assert.deepEqual(
    deriveModeCapabilities({ mode: 'map', activeMap: null, hasVisualServo: true }),
    {
      autoOpenTeleop: true,
      teleopIsTakeover: false,
      canPickSingleGoal: false,
      canDirectExplore: false,
      canUseRoutes: false,
      canFollow: false,
      canRelocalize: false,
      canSaveLiveMap: true,
      canStopTask: true,
    },
  )

  // Saved-map navigation: autonomy takeover, goal/route/follow/reloc enabled, no save map.
  assert.deepEqual(
    deriveModeCapabilities({
      mode: 'nav',
      activeMap: 'office',
      savedMapRelocalizeSupported: true,
      hasVisualServo: true,
    }),
    {
      autoOpenTeleop: false,
      teleopIsTakeover: true,
      canPickSingleGoal: true,
      canDirectExplore: false,
      canUseRoutes: true,
      canFollow: true,
      canRelocalize: true,
      canSaveLiveMap: false,
      canStopTask: true,
    },
  )

  // Mapless navigation: single-point and ad-hoc multi-point enabled, no relocalization.
  assert.deepEqual(
    deriveModeCapabilities({
      mode: 'nav',
      activeMap: null,
      savedMapRelocalizeSupported: true,
      hasVisualServo: true,
    }),
    {
      autoOpenTeleop: false,
      teleopIsTakeover: true,
      canPickSingleGoal: true,
      canDirectExplore: false,
      canUseRoutes: true,
      canFollow: true,
      canRelocalize: false,
      canSaveLiveMap: false,
      canStopTask: true,
    },
  )

  // Mapless follow (auto-entered from standby): no goal/route/reloc/duplicate stop-task.
  assert.deepEqual(
    deriveModeCapabilities({
      mode: 'nav',
      activeMap: null,
      savedMapRelocalizeSupported: true,
      hasVisualServo: true,
      followActive: true,
    }),
    {
      autoOpenTeleop: false,
      teleopIsTakeover: true,
      canPickSingleGoal: false,
      canDirectExplore: false,
      canUseRoutes: false,
      canFollow: true,
      canRelocalize: false,
      canSaveLiveMap: false,
      canStopTask: false,
    },
  )

  // Live exploration: directed explore + save map, no route/follow/reloc.
  assert.deepEqual(
    deriveModeCapabilities({
      mode: 'explore',
      activeMap: null,
      exploreRoute: 'live',
      savedMapRelocalizeSupported: true,
      hasVisualServo: true,
    }),
    {
      autoOpenTeleop: false,
      teleopIsTakeover: true,
      canPickSingleGoal: false,
      canDirectExplore: true,
      canUseRoutes: false,
      canFollow: false,
      canRelocalize: false,
      canSaveLiveMap: true,
      canStopTask: true,
    },
  )

  // Saved-map coverage exploration: directed explore + reloc, no save map or routes.
  assert.deepEqual(
    deriveModeCapabilities({
      mode: 'explore',
      activeMap: 'office',
      exploreRoute: 'map',
      savedMapRelocalizeSupported: true,
      hasVisualServo: true,
    }),
    {
      autoOpenTeleop: false,
      teleopIsTakeover: true,
      canPickSingleGoal: false,
      canDirectExplore: true,
      canUseRoutes: false,
      canFollow: false,
      canRelocalize: true,
      canSaveLiveMap: false,
      canStopTask: true,
    },
  )
})

test('follow task lives in scene tools rather than duplicating a 6th mode pill', () => {
  const appSource = readFileSync(new URL('../src/App.tsx', import.meta.url), 'utf8')
  const hudSource = readFileSync(new URL('../src/components/scene/SceneHud.tsx', import.meta.url), 'utf8')
  const modeBar = appSource.match(/className="mode-switcher-bar"[\s\S]*?<\/div>/)?.[0] ?? ''
  assert.ok(modeBar.length > 0)
  assert.doesNotMatch(modeBar, /handleQuickFollow|停止跟人/)
  assert.match(hudSource, /canFollow && onToggleFollow/)
  assert.match(hudSource, /canUseRoutes && !mapEditing/)
  assert.match(appSource, /visualServo\.detector_ready !== false/)
  assert.equal(operatorReasonMessage('detector_unavailable', 'zh'), '视觉未就绪')
})
