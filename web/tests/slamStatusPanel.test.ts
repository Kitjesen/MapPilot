import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'

const source = readFileSync(new URL('../src/components/SlamStatusPanel.tsx', import.meta.url), 'utf8')

test('localization panel distinguishes unavailable feature checks and keeps operator copy free of jargon', () => {
  assert.match(source, /degeneracyAvailable === false/)
  assert.match(source, /特征检测未就绪/)
  assert.match(source, /等待环境特征/)
  assert.doesNotMatch(source, /<span[^>]*>SLAM<\/span>|SLAM Hz|等待 LiDAR 几何|仅诊断，未抑制/)
})

test('localization panel distinguishes observation-only from active mitigation and gates raw vectors behind debug mode', () => {
  assert.match(source, /principal_directions/)
  assert.match(source, /PARTIAL.*UNOBSERVABLE/)
  assert.match(source, /debugMode && weakModes\.map/)
  assert.match(source, /仅监测/)
  assert.match(source, /已启用自动修正/)
  assert.match(source, /环境特征充足/)
})
