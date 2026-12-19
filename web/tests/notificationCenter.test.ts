import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'

import {
  MAX_NOTIFICATIONS,
  NOTIFICATION_STORAGE_KEY,
  formatNotificationTime,
  loadNotifications,
  markAllNotificationsRead,
  markNotificationRead,
  recordNotification,
  removeNotification,
  saveNotifications,
  shouldRecordNotification,
} from '../src/services/notificationStore.ts'

function memoryStorage() {
  const map = new Map<string, string>()
  return {
    getItem: (key: string) => map.get(key) ?? null,
    setItem: (key: string, value: string) => { map.set(key, value) },
    map,
  }
}

test('notificationStore records, deduplicates bursts, caps length, and persists to storage', () => {
  const storage = memoryStorage()
  let items = recordNotification([], { message: '路线已保存', kind: 'success', now: 100_000 })
  assert.equal(items.length, 1)
  assert.equal(items[0].count, 1)
  assert.equal(items[0].read, false)

  // Identical burst within 15s bumps repeat count instead of duplicating cards.
  items = recordNotification(items, { message: '路线已保存', kind: 'success', now: 105_000 })
  assert.equal(items.length, 1)
  assert.equal(items[0].count, 2)
  assert.equal(items[0].updatedAt, 105_000)

  // Different message prepends newest-first.
  items = recordNotification(items, { message: '导航目标不可达', kind: 'error', source: 'alert', now: 110_000 })
  assert.equal(items.length, 2)
  assert.equal(items[0].message, '导航目标不可达')
  assert.equal(items[0].source, 'alert')

  saveNotifications(items, storage)
  assert.ok(storage.map.has(NOTIFICATION_STORAGE_KEY))

  const reloaded = loadNotifications(storage)
  assert.equal(reloaded.length, 2)
  assert.equal(reloaded[0].message, '导航目标不可达')
  assert.equal(reloaded[1].count, 2)

  const afterOneRead = markNotificationRead(reloaded, reloaded[0].id)
  assert.equal(afterOneRead[0].read, true)
  assert.equal(afterOneRead[1].read, false)

  const afterAllRead = markAllNotificationsRead(afterOneRead)
  assert.ok(afterAllRead.every(item => item.read))

  const afterRemove = removeNotification(afterAllRead, afterAllRead[0].id)
  assert.equal(afterRemove.length, 1)
  assert.equal(afterRemove[0].message, '路线已保存')

  // Enforces MAX_NOTIFICATIONS cap cleanly.
  let many = afterRemove
  for (let i = 0; i < MAX_NOTIFICATIONS + 15; i += 1) {
    many = recordNotification(many, { message: `msg-${i}`, kind: 'info', now: 200_000 + i * 20_000 })
  }
  assert.equal(many.length, MAX_NOTIFICATIONS)
})

test('formatNotificationTime formats relative and clock timestamps cleanly', () => {
  const now = new Date(2026, 10, 25, 14, 30, 0).getTime()
  assert.equal(formatNotificationTime(now - 20_000, now, 'zh'), '刚刚')
  assert.equal(formatNotificationTime(now - 5 * 60_000, now, 'zh'), '5 分钟前')
  assert.equal(formatNotificationTime(new Date(2026, 10, 25, 9, 5, 0).getTime(), now, 'zh'), '09:05')
  assert.equal(formatNotificationTime(new Date(2026, 10, 24, 18, 40, 0).getTime(), now, 'zh'), '11-24 18:40')
})

test('RouteDraftCard uses horizontal header, borderless frosted empty well, and styled loop select', () => {
  const tsx = readFileSync(new URL('../src/components/scene/RouteDraftCard.tsx', import.meta.url), 'utf8')
  const css = readFileSync(new URL('../src/components/SceneView.module.css', import.meta.url), 'utf8')
  assert.match(tsx, /styles\.routeHeader/)
  assert.match(tsx, /styles\.routePolicySelect/)
  assert.match(tsx, /styles\.routePrimaryBtn/)
  assert.match(css, /\.routeHeader\s*\{[^}]*display:\s*flex;[^}]*justify-content:\s*space-between/s)
  assert.match(css, /\.routeMetaRow\s*\{[^}]*grid-template-columns:/s)
  assert.match(css, /\.routePolicySelect\s*\{/)
  assert.match(css, /\.routeDraftEmpty\s*\{[^}]*border:\s*0/s)
  assert.doesNotMatch(css, /\.routeDraftEmpty\s*\{[^}]*dashed/s)
})

test('shouldRecordNotification excludes transient info hints and keeps high-signal events', () => {
  assert.equal(MAX_NOTIFICATIONS, 30)
  assert.equal(shouldRecordNotification('info'), false)
  assert.equal(shouldRecordNotification('success'), true)
  assert.equal(shouldRecordNotification('warn'), true)
  assert.equal(shouldRecordNotification('error'), true)
})

test('NotificationBell uses integrated trigger and independent translucent floating glass cards', () => {
  const bellCss = readFileSync(new URL('../src/components/NotificationBell.module.css', import.meta.url), 'utf8')
  const appCss = readFileSync(new URL('../src/App.css', import.meta.url), 'utf8')
  assert.match(bellCss, /\.triggerInline\s*\{/)
  assert.match(bellCss, /\.stack\s*\{/)
  assert.match(bellCss, /\.card\s*\{[^}]*backdrop-filter:/s)
  assert.match(bellCss, /\.card\s*\{[^}]*border:\s*0/s)
  assert.match(bellCss, /\.logPill\s*\{/)
  assert.doesNotMatch(bellCss, /-webkit-backdrop-filter/)
  assert.match(appCss, /--hud-surface:\s*(?:rgba\(255,\s*255,\s*255,\s*0\.\d+\)|rgb\(25\d\s+25\d\s+255\s*\/\s*\d+%\))/)
  assert.match(appCss, /--hud-surface-hover:\s*rgba\(/)
})

