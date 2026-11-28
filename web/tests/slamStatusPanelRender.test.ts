import assert from 'node:assert/strict'
import test from 'node:test'
import { createElement } from 'react'
import { renderToStaticMarkup } from 'react-dom/server'
import { createServer } from 'vite'

test('localization panel renders operator-friendly geometry states and reserves raw vectors for debug mode', async () => {
  const server = await createServer({ server: { middlewareMode: true }, appType: 'custom' })
  try {
    const { SlamStatusPanel } = await server.ssrLoadModule('/src/components/SlamStatusPanel.tsx')
    const render = (geometry: Record<string, unknown>, debug = false) => renderToStaticMarkup(createElement(
      SlamStatusPanel, {
        locale: 'zh',
        showToast: () => {},
        debug,
        sseState: { session: null, slamDiag: { data: { ltlio_degeneracy: geometry } } },
      },
    ))

    const unavailable = render({ available: false, guidance: 'awaiting_lidar_geometry' })
    assert.match(unavailable, /特征检测未就绪/)
    assert.match(unavailable, /等待环境特征/)
    assert.doesNotMatch(unavailable, /环境特征充足|LiDAR|SLAM/)

    const categories = ['UNOBSERVABLE', ...Array<string>(5).fill('OBSERVABLE')]
    const principal_directions = Array.from({ length: 6 }, (_, i) =>
      Array.from({ length: 6 }, (_, j) => i === 0 ? (j === 3 ? 1 : 0) : (j === i ? 1 : 0)))

    const weakOperator = render({
      available: true,
      categories,
      principal_directions,
      direction_frame: 'imu',
      rotation_scale_m: 1.2,
      update_applied: false,
      guidance: 'turn_or_retrace_for_features',
    }, false)
    assert.match(weakOperator, /部分方向特征较弱/)
    assert.match(weakOperator, /转向或回退以获取特征/)
    assert.match(weakOperator, /仅监测/)
    assert.doesNotMatch(weakOperator, /已启用自动修正|UNOBSERVABLE|Rx Ry Rz/)

    const weakDebug = render({
      available: true,
      categories,
      principal_directions,
      direction_frame: 'imu',
      rotation_scale_m: 1.2,
      update_applied: false,
      guidance: 'turn_or_retrace_for_features',
    }, true)
    assert.match(weakDebug, /UNOBSERVABLE/)
    assert.match(weakDebug, /Rx Ry Rz \/ Tx Ty Tz/)
    assert.match(weakDebug, /1\.00/)

    const applied = render({
      available: true,
      categories,
      principal_directions,
      update_applied: true,
      guidance: 'turn_or_retrace_for_features',
    }, false)
    assert.match(applied, /已启用自动修正/)
    assert.doesNotMatch(applied, /仅监测/)

    const healthy = render({
      available: true,
      categories: Array<string>(6).fill('OBSERVABLE'),
      principal_directions,
      update_applied: false,
      guidance: 'none',
    }, false)
    assert.match(healthy, /环境特征充足/)
    assert.doesNotMatch(healthy, /UNOBSERVABLE/)

    // Native C++ SLAM reports [0, 1] confidence (higher is better), not residual error.
    const nativeGood = renderToStaticMarkup(createElement(SlamStatusPanel, {
      locale: 'zh',
      showToast: () => {},
      sseState: { session: { mode: 'mapping', icp_quality: 0.94, health_source: 'slam_runtime' } },
    }))
    assert.match(nativeGood, /匹配质量<\/span><strong>良好<\/strong>/)

    const nativeLow = renderToStaticMarkup(createElement(SlamStatusPanel, {
      locale: 'zh',
      showToast: () => {},
      sseState: { session: { mode: 'mapping', icp_quality: 0.35, health_source: 'slam_runtime' } },
    }))
    assert.match(nativeLow, /匹配质量<\/span><strong>偏低<\/strong>/)
  } finally {
    await server.close()
  }
})
