import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'

const source = readFileSync(new URL('../src/components/Scene3D.tsx', import.meta.url), 'utf8')

test('scene goal picking keeps the measured 3D point before using the floor fallback', () => {
  assert.match(source, /onPendingGoal\?: \(x: number, y: number, z\?: number\) => void/)
  assert.match(source, /intersectObjects\(pickableClouds, false\)\[0\]/)
  assert.match(source, /const \[wx, wy, wz\] = threeToLingtu/) 
  assert.match(source, /onPendingGoal\?\.\(wx, wy, wz\)/)
})
