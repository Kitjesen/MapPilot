import assert from 'node:assert/strict'
import test from 'node:test'
import {
  controlOwnerBadge,
  fetchModeStatus,
  formatModeControlError,
  modeDisplayLabel,
  parseControlState,
  resolveControlState,
  submitModeStop,
  submitModeSwitch,
  ModeControlError,
  RUNTIME_MODES,
} from '../src/services/modeControl.ts'

test('modeControl service targets direct /api/v1/mode routes', async () => {
  const originalFetch = globalThis.fetch
  const calls: Array<{ url: string; method?: string; headers?: HeadersInit; body?: string }> = []
  globalThis.fetch = (async (input: RequestInfo | URL, init?: RequestInit) => {
    const url = typeof input === 'string' ? input : input.toString()
    calls.push({ url, method: init?.method, headers: init?.headers, body: typeof init?.body === 'string' ? init.body : undefined })
    if (url.endsWith('/switch') && init?.body?.includes('"bogus"')) {
      return new Response(JSON.stringify({ ok: false, error: 'invalid_mode', message: 'bad mode' }), {
        status: 400,
        headers: { 'Content-Type': 'application/json' },
      })
    }
    return new Response(JSON.stringify({
      ok: true,
      available: true,
      mode: 'teleop_avoid',
      session_mode: 'idle',
      control_mode: 'teleop_avoid',
      slam_mode: 'odometry',
      profile: 'standard',
      env: 'real',
      active_map: null,
      map_name: null,
      teleop_avoid: true,
      explore_route: null,
      map_save_allowed: false,
      session_id: 'persistent',
      switching: false,
      target_mode: null,
      last_error: null,
      updated_at: 1,
      available_modes: [...RUNTIME_MODES],
    }), { status: 200, headers: { 'Content-Type': 'application/json' } })
  }) as typeof fetch

  try {
    const status = await fetchModeStatus()
    assert.equal(status.mode, 'teleop_avoid')
    await submitModeSwitch({ mode: 'nav', map_name: 'office' })
    await submitModeSwitch({ mode: 'nav', allow_mapless: true })
    await submitModeStop('done')
    assert.deepEqual(calls.map(c => [c.method, c.url]), [
      ['GET', '/api/v1/mode'],
      ['POST', '/api/v1/mode/switch'],
      ['POST', '/api/v1/mode/switch'],
      ['POST', '/api/v1/mode/stop'],
    ])
    assert.equal(JSON.parse(calls[2]!.body!).allow_mapless, true)
    assert.equal((calls[1]!.headers as Record<string, string>)['X-Operator-Id'], 'web-dashboard')
    assert.equal((calls[3]!.headers as Record<string, string>)['X-Operator-Id'], 'web-dashboard')
    await assert.rejects(
      () => submitModeSwitch({ mode: 'bogus' as never }),
      (err: unknown) => err instanceof ModeControlError && err.status === 400 && err.code === 'invalid_mode' && err.message === '模式无效',
    )

    globalThis.fetch = (async () => new Response(JSON.stringify({
      ok: false,
      error: 'control_lease',
      message: 'Another operator currently owns motion control.',
    }), { status: 403, headers: { 'Content-Type': 'application/json' } })) as typeof fetch
    await assert.rejects(
      () => submitModeSwitch({ mode: 'map' }),
      (err: unknown) => err instanceof ModeControlError && err.status === 403 && err.code === 'control_lease' && err.message === '控制权被占用',
    )

    globalThis.fetch = (async () => new Response(JSON.stringify({
      ok: false,
      error: 'estop_latched',
      message: 'Mode switch blocked while E-STOP is latched; clear E-STOP first',
    }), { status: 409, headers: { 'Content-Type': 'application/json' } })) as typeof fetch
    await assert.rejects(
      () => submitModeSwitch({ mode: 'map' }),
      (err: unknown) => err instanceof ModeControlError && err.status === 409 && err.code === 'estop_latched' && err.message === '急停已触发',
    )

    globalThis.fetch = (async () => new Response(JSON.stringify({
      ok: false,
      error: 'nav_commands_unavailable',
      message: 'Native navigation command client is unavailable',
    }), { status: 503, headers: { 'Content-Type': 'application/json' } })) as typeof fetch
    await assert.rejects(
      () => submitModeSwitch({ mode: 'map' }),
      (err: unknown) => err instanceof ModeControlError && err.status === 503 && err.code === 'nav_commands_unavailable' && err.message === '控制未连接',
    )

    globalThis.fetch = (async () => new Response('Service Unavailable', { status: 503 })) as typeof fetch
    await assert.rejects(
      () => fetchModeStatus(),
      (err: unknown) => err instanceof ModeControlError && err.status === 503 && err.code === 'mode_switch_failed' && err.message === '切换失败',
    )
  } finally {
    globalThis.fetch = originalFetch
  }
})

// Parses both effective_owner/delegated and owner/yunzhuo control_state schemas.
test('control state parsing', () => {
  assert.deepEqual(
    parseControlState({
      effective_owner: 'yunzhuo_avoid',
      delegated: true,
      await_center_unlock: true,
      motion_ready: true,
      mode: 'teleop_avoid',
    }),
    {
      owner: 'yunzhuo_avoid',
      delegated: true,
      awaitCenterUnlock: true,
      delegationDegraded: false,
      yunzhuoAvailable: null,
      mode: 'teleop_avoid',
    },
  )

  assert.deepEqual(
    parseControlState({
      owner: 'yunzhuo_direct',
      delegation_degraded: true,
      yunzhuo: { delegated: false, await_center_unlock: true, available: false },
    }),
    {
      owner: 'yunzhuo_direct',
      delegated: false,
      awaitCenterUnlock: true,
      delegationDegraded: true,
      yunzhuoAvailable: false,
      mode: null,
    },
  )

  const resolved = resolveControlState(
    {
      robotStatus: { type: 'robot_status', ts: 20, control_state: { effective_owner: 'web_teleop', delegated: true, mode: 'teleop_avoid' } },
      mode: { updated_at: 10, control_state: { effective_owner: 'idle', delegated: true, mode: 'teleop_avoid' } } as never,
      stateSnapshot: null,
    },
    null,
  )
  assert.equal(resolved?.owner, 'web_teleop')

  assert.equal(controlOwnerBadge('estop', 'zh')?.label, '急停锁定')
  assert.equal(controlOwnerBadge('yunzhuo_direct', 'zh')?.label, '遥控直控')
  assert.equal(controlOwnerBadge('yunzhuo_avoid', 'zh')?.label, '遥控避障')
  assert.equal(controlOwnerBadge('web_teleop', 'zh')?.label, '网页手控')
  assert.equal(controlOwnerBadge('autonomy', 'zh')?.label, '自主运行')
  assert.equal(controlOwnerBadge('idle', 'zh'), null)
})

test('relocalization error formatting and mode labels', () => {
  assert.equal(formatModeControlError(undefined, 'relocalization_timeout'), '定位超时')
  assert.equal(formatModeControlError(undefined, 'relocalization_failed: icp_diverged'), '定位失败')
  assert.equal(formatModeControlError(undefined, 'relocalization_ambiguous'), '定位不唯一')
  assert.equal(formatModeControlError(undefined, 'relocalization_hold_release_rejected: busy'), '定位待确认')
  assert.equal(modeDisplayLabel('teleop_avoid', 'zh'), '避障遥控')
  assert.equal(modeDisplayLabel('nav', 'zh'), '导航')
})
