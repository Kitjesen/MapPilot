import assert from 'node:assert/strict'
import test from 'node:test'
import { GatewayApiError, previewNavigationPlan } from '../src/services/api.ts'
import { navigationGoalErrorMessage, navigationPreviewErrorMessage, navigationPreviewIsCurrent, navigationPlanEndpoint, sceneGoalHeight, navigationSupportHeightFromRunPlan } from '../src/services/navigationPreview.ts'
import type { PlanPreviewResponse } from '../src/types/index.ts'

const originalFetch = globalThis.fetch
test.afterEach(() => { globalThis.fetch = originalFetch })

test('preview service errors stay distinct from infeasible paths and editable target validation', () => {
  assert.equal(navigationPreviewErrorMessage('规划失败：local_review_preview_service_unavailable'), '预览服务未就绪')
  assert.equal(navigationPreviewErrorMessage('规划失败：Failed to fetch'), '预览服务未就绪')
  assert.equal(navigationPreviewErrorMessage('无法生成路线：collision_at_trajectory_start'), '起点碰撞')
  assert.equal(navigationPreviewErrorMessage('无法生成路线：support_disconnected'), '地形不连通')
  assert.equal(navigationPreviewErrorMessage('规划失败：collision_stale'), '雷达图过期')
  assert.equal(navigationPreviewErrorMessage('无法生成路线：雷达图过期'), '雷达图过期')
  assert.equal(navigationPreviewErrorMessage('无可用路线'), '无可用路线')
  assert.equal(navigationPreviewErrorMessage('请输入目标高度'), '请输入目标高度')
  assert.equal(navigationPreviewErrorMessage('连接断开，等待恢复'), '连接断开，等待恢复')
  assert.equal(navigationPreviewErrorMessage('下发失败：goal_terminal_pending'), '下发失败：goal_terminal_pending')
})

test('goal feedback distinguishes a native refusal from an unconfirmed reply', () => {
  const refused = new GatewayApiError(409, {
    error: 'native_command_rejected', detail: { reason_code: 'estop_latched' },
  })
  assert.match(navigationGoalErrorMessage(refused, 'zh'), /急停锁定/)
  const unknown = new GatewayApiError(503, {
    error: 'native_command_unconfirmed', detail: { reason_code: 'native_command_unconfirmed' },
  })
  const message = navigationGoalErrorMessage(unknown, 'zh')
  assert.match(message, /未确认/)
  assert.match(message, /核对任务/)
  assert.doesNotMatch(message, /未接受|拒绝/)
})

test('the direct plan preview API forwards the effective acceptance radius', async () => {
  let body: Record<string, unknown> | null = null
  globalThis.fetch = async (_input, init) => {
    body = JSON.parse(String(init?.body)) as Record<string, unknown>
    return Response.json({
      schema_version: 1,
      ok: true,
      feasible: false,
      frame_id: 'map',
      start: null,
      goal: { x: 1, y: 2, z: 0.3 },
      path: [],
      count: 0,
      source: 'native_nav',
      reasons: ['no_path'],
      ts: 1,
    })
  }

  await previewNavigationPlan(1, 2, 0.3, 0.25)

  assert.deepEqual(body, {
    x: 1,
    y: 2,
    z: 0.3,
    acceptance_radius_m: 0.25,
  })
})

test('a preview cannot authorize a path from a robot pose that has since moved', () => {
  const preview = { feasible: true, frame_id: 'map', start: { x: 1, y: 2, z: .2 } } as PlanPreviewResponse
  assert.equal(navigationPreviewIsCurrent(preview, { x: 1.1, y: 2, z: .2 }), true)
  assert.equal(navigationPreviewIsCurrent(preview, { x: 2, y: 2, z: .2 }), false)
  assert.equal(navigationPreviewIsCurrent(preview, { x: 2, y: 2, z: .2 }, 2.0), true)
  assert.equal(navigationPreviewIsCurrent(preview, { x: 3.5, y: 2, z: .2 }, 2.0), false)
  assert.equal(navigationPreviewIsCurrent(preview, { x: 1, y: 2, z: 1.2 }), false)
  assert.equal(navigationPreviewIsCurrent(preview, null), false)
  assert.equal(navigationPreviewIsCurrent(preview, { x: 1, y: 2, z: null }), false)
  assert.equal(navigationPreviewIsCurrent({ ...preview, frame_id: 'odom' }, preview.start), false)
  assert.equal(navigationPreviewIsCurrent({ ...preview, feasible: false }, preview.start), false)
})

test('planar map clicks preserve continuous body height across the old 20 cm slice boundary', () => {
  assert.equal(sceneGoalHeight(-.01), -.01)
  assert.equal(sceneGoalHeight(.01), .01)
  assert.equal(sceneGoalHeight(.0184659), .0184659)
})

test('an explicit 3D target keeps its elevation while missing height cannot become z=0', () => {
  assert.equal(sceneGoalHeight(.02, 1.25), 1.25)
  assert.equal(sceneGoalHeight(.02, 0), 0)
  for (const z of [null, undefined, NaN, Infinity]) assert.equal(sceneGoalHeight(z), null)
  assert.equal(sceneGoalHeight(.02, NaN), null)
})

test('surface picks use the selected RunPlan support height once across levels', () => {
  for (const support of [.435, .32, 0]) {
    const height = navigationSupportHeightFromRunPlan({ host: { config: { octoplanner3d_support_height_m: support } } })
    for (const floor of [0, 1.8, 3.6]) {
      const target = sceneGoalHeight(.435, floor, 'surface', height)
      assert.equal(target, floor + support)
      assert.equal(sceneGoalHeight(.435, target!), target, 'manual/preview body coordinates must not be raised again')
    }
  }
  for (const value of [undefined, null, NaN, Infinity, -.1, '.435']) {
    const height = navigationSupportHeightFromRunPlan({ host: { config: { octoplanner3d_support_height_m: value } } })
    assert.equal(height, null)
    assert.equal(sceneGoalHeight(.435, 3.6, 'surface', height), null)
  }
  assert.equal(sceneGoalHeight(.435, undefined, 'surface', .435), null)
  assert.equal(sceneGoalHeight(.435, 3.6, 'plane', null), 3.6)
})


test('planned endpoint comes from the native feasible path without replacing the selected target', () => {
  const requested = { x: 2, y: 3, z: .435 }
  const end = { x: 2.1, y: 3, z: .455 }
  const preview = { ok: true, feasible: true, frame_id: 'map', goal: { ...requested }, path: [{ x: 0, y: 0, z: .435 }, end] } as PlanPreviewResponse
  const resolved = navigationPlanEndpoint(preview, requested)
  assert.ok(resolved)
  assert.deepEqual([resolved.x, resolved.y, resolved.z], [end.x, end.y, end.z])
  assert.ok(Math.abs(resolved.offset - Math.hypot(.1, .02)) < 1e-9)
  assert.deepEqual(requested, { x: 2, y: 3, z: .435 })
  assert.equal(navigationPlanEndpoint({ ...preview, path: [] }, requested), null)
  assert.equal(navigationPlanEndpoint({ ...preview, feasible: false }, requested), null)
  assert.equal(navigationPlanEndpoint({ ...preview, frame_id: 'odom' }, requested), null)
  assert.equal(navigationPlanEndpoint({ ...preview, path: [{ ...end, z: NaN }] }, requested), null)
  assert.equal(navigationPlanEndpoint(preview, { ...requested, x: 8 }), null)
  assert.equal(navigationPlanEndpoint(preview, { ...requested, z: undefined }), null)
  assert.equal(navigationPlanEndpoint({ ...preview, path: [requested] }, requested)?.offset, 0)
})

test('preview refusal codes distinguish invalid goals, support, computation and unknown failures', () => {
  for (const [reason, message] of [
    ['goal_outside_static_map', '目标超界'], ['start_unsupported', '起点无支撑'],
    ['start_occupied', '起点受阻'], ['goal_snap_exhausted', '重新选点'],
    ['active_octomap_not_configured', '地图未就绪'], ['odometry_not_ready', '定位未就绪'],
    ['search_iteration_limit', '规划超限'], ['preview_timeout', '预览超时'],
    ['active_map_changed_during_planning', '地图已变更'], ['preview_result_invalid', '预览无效'],
  ]) assert.ok(navigationPreviewErrorMessage(`无法生成路线：${reason}`).includes(message))
  assert.doesNotMatch(navigationPreviewErrorMessage('无法生成路线：goal_snap_exhausted'), /目标.*被障碍占据/)
  assert.equal(navigationPreviewErrorMessage('无法生成路线：new_native_reason'), '导航受限')
  assert.match(navigationPreviewErrorMessage('无法生成路线：start_unsupported；preview_timeout'), /起点无支撑.*预览超时/)
})
