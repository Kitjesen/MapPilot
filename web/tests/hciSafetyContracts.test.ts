import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'
import { teleopInputBlocked } from '../src/services/teleopControl.ts'
import { TeleopWsClient } from '../src/services/teleopWsClient.ts'
import { parseInitialPose } from '../src/services/localizationInitialPose.ts'
import type { NavigationStatusResponse, ProductName } from '../src/types/index.ts'

function readSrc(relPath: string): string {
  return readFileSync(new URL(`../src/${relPath}`, import.meta.url), 'utf8')
}

function makeNav(overrides: Partial<NavigationStatusResponse> = {}): NavigationStatusResponse {
  return {
    schema_version: 3,
    ts: 100,
    task: { state: 'IDLE', task_id: null, reason: '' },
    goal_admission: { state: 'ACCEPTING', reason: '' },
    control: { authority: 'NONE', resume_required: false, reason: '' },
    motion: { permission: 'CLEAR', observation: 'QUIET', stop_confirmation: 'CONFIRMED', reason: '' },
    ...overrides,
  }
}

// ESTOPPED and UNKNOWN motion permission must block teleop across every runtime mode, while explore allows takeover.
test('blocks estop across all modes', () => {
  const products: ProductName[] = ['teleop', 'teleop_avoid', 'map', 'nav', 'explore']
  for (const product of products) {
    const estopped = makeNav({
      control: { authority: 'NONE', resume_required: false, reason: '' },
      motion: { permission: 'ESTOPPED', observation: 'QUIET', stop_confirmation: 'CONFIRMED', reason: 'estop' },
    })
    assert.equal(teleopInputBlocked(product, estopped), true, `${product} must block on ESTOPPED`)

    const unknown = makeNav({
      control: { authority: 'NONE', resume_required: false, reason: '' },
      motion: { permission: 'UNKNOWN', observation: 'UNKNOWN', stop_confirmation: 'UNKNOWN', reason: '' },
    })
    assert.equal(teleopInputBlocked(product, unknown), true, `${product} must block on UNKNOWN`)
  }

  const exploreTakeover = makeNav({
    control: { authority: 'OPERATOR', resume_required: true, reason: 'operator_takeover' },
    motion: { permission: 'HELD', observation: 'MOVING', stop_confirmation: 'NOT_REQUESTED', reason: 'operator_takeover' },
  })
  assert.equal(teleopInputBlocked('explore', exploreTakeover), false)
  assert.equal(teleopInputBlocked('nav', exploreTakeover), false)
  assert.equal(teleopInputBlocked('teleop_avoid', exploreTakeover), true)
})

// Repeated 4409 / control_in_use closures stop auto-reconnecting instead of spamming forever.
test('caps occupied teleop reconnects', async () => {
  const sockets: Array<{
    readyState: number
    sent: string[]
    onopen: ((event: Event) => void) | null
    onmessage: ((event: MessageEvent) => void) | null
    onclose: ((event: CloseEvent) => void) | null
    onerror: ((event: Event) => void) | null
    send: (data: string) => void
    close: () => void
  }> = []
  const client = new TeleopWsClient({
    url: '/ws/teleop',
    reconnectDelayMs: 1,
    socketFactory: () => {
      const socket = {
        readyState: 0,
        sent: [] as string[],
        onopen: null as ((event: Event) => void) | null,
        onmessage: null as ((event: MessageEvent) => void) | null,
        onclose: null as ((event: CloseEvent) => void) | null,
        onerror: null as ((event: Event) => void) | null,
        send(data: string) { this.sent.push(data) },
        close() {
          this.readyState = 3
          this.onclose?.({ type: 'close', code: 4409 } as CloseEvent)
        },
      }
      sockets.push(socket)
      return socket
    },
  })

  try {
    client.connect()
    for (let i = 0; i < 4; i++) {
      await new Promise(resolve => setTimeout(resolve, 15))
      const current = sockets.at(-1)
      if (current && current.readyState === 0) {
        current.readyState = 1
        current.onopen?.({ type: 'open' } as Event)
        current.onmessage?.({ data: JSON.stringify({ type: 'control_rejected', error: 'control_in_use' }) } as MessageEvent)
        current.close()
      }
    }
    await new Promise(resolve => setTimeout(resolve, 30))
    // Initial connect + 2 retries = 3 sockets total, then stops auto-reconnecting.
    assert.equal(sockets.length, 3)
  } finally {
    client.disconnect()
  }
})

// Manual initial pose validation message matches the degree input label.
test('pose validation reports degrees', () => {
  assert.throws(() => parseInitialPose({ x: '', y: '0', z: '0', yaw: '0' }), /航向（°）/)
})

// Verify key P0/P1 HCI safety and modal contracts stay wired in UI components.
test('enforces HCI safety contracts', () => {
  const app = readSrc('App.tsx')
  assert.match(app, /data-slide-release="true"/)
  assert.match(app, /data-soft-hold="true"/)
  assert.match(app, /if \(document\.querySelector\('\[aria-label="遥控模式"\]'\)\) return/)
  assert.match(app, /<SystemAlertStrip[\s\S]*hidden=\{!sceneWorkspace && !estop\}/)

  const slide = readSrc('components/SlideReleaseModal.tsx')
  assert.match(slide, /cancelBtnRef\.current\?\.focus\(\)/)
  assert.doesNotMatch(slide, /event\.key === 'End' \|\| event\.key === 'Enter' \|\| event\.key === ' '/)
  assert.match(slide, /isOutsideDialog/)

  const goalCard = readSrc('components/scene/GoalConfirmCard.tsx')
  assert.match(goalCard, /dialog\[open\]:not\(\[data-non-blocking\]\)/)
  assert.match(goalCard, /!target\?\.closest\('button, a, summary, \[role="button"\], \[role="menuitem"\]'\)/)

  const cameraPip = readSrc('components/scene/CameraPip.tsx')
  assert.match(cameraPip, /if \(!expanded \|\| !hasFrame\) return/)

  const toast = readSrc('hooks/useToast.ts')
  assert.match(toast, /if \(next\.length === 0\) pausedRef\.current = false/)

  const mapEditor = readSrc('components/MapEditor.tsx')
  assert.match(mapEditor, /放弃草稿/)
  assert.match(mapEditor, /dialog\[open\]:not\(\[data-non-blocking\]\)/)

  const sceneCss = readSrc('components/SceneView.module.css')
  assert.match(sceneCss, /\.quickRelocBanner\s*\{[\s\S]*pointer-events:\s*auto/)

  const agentConv = readSrc('components/AgentConversation.tsx')
  assert.doesNotMatch(agentConv, /\(teleop_avoid\)/)
  assert.match(agentConv, /text\('Summarizing', '整理结果'\)/)
})

// Takeover appends takeover=1 once and 4410 displacement halts auto-reconnect.
test('teleop takeover query and displaced 4410 stop reconnect', async () => {
  const urls: string[] = []
  const sockets: Array<{
    readyState: number
    onopen: ((e: Event) => void) | null
    onmessage: ((e: MessageEvent) => void) | null
    onerror: ((e: Event) => void) | null
    onclose: ((e: { code?: number }) => void) | null
    send: () => void
    close: (code?: number) => void
  }> = []
  const client = new TeleopWsClient({
    url: '/ws/teleop',
    reconnectDelayMs: 5,
    socketFactory: (url: string) => {
      urls.push(url)
      const sock = {
        readyState: 0,
        onopen: null as ((e: Event) => void) | null,
        onmessage: null as ((e: MessageEvent) => void) | null,
        onerror: null as ((e: Event) => void) | null,
        onclose: null as ((e: { code?: number }) => void) | null,
        send() {},
        close(code = 1000) {
          this.readyState = 3
          this.onclose?.({ code })
        },
      }
      sockets.push(sock)
      return sock
    },
  })
  try {
    client.connect({ takeover: true })
    assert.match(urls[0], /takeover=1/)
    sockets[0].readyState = 1
    sockets[0].onopen?.({ type: 'open' } as Event)
    sockets[0].onmessage?.({ data: JSON.stringify({ type: 'control_rejected', error: 'control_taken_over' }) } as MessageEvent)
    sockets[0].close(4410)
    await new Promise(resolve => setTimeout(resolve, 25))
    assert.equal(sockets.length, 1, 'displaced 4410 socket must not auto-reconnect')
  } finally {
    client.disconnect()
  }
})

// Explicit takeover reconnects with takeover=1 even when the socket is already open.
test('teleop takeover replaces an already-open socket on external_control_in_use', () => {
  const urls: string[] = []
  let closedCount = 0
  const client = new TeleopWsClient({
    url: '/ws/teleop',
    reconnectDelayMs: 5,
    socketFactory: (url: string) => {
      urls.push(url)
      return {
        readyState: 1,
        onopen: null,
        onmessage: null,
        onerror: null,
        onclose: null,
        send() {},
        close() {
          closedCount += 1
        },
      }
    },
  })
  try {
    client.connect()
    assert.equal(urls.length, 1)
    assert.doesNotMatch(urls[0], /takeover=1/)
    client.connect({ takeover: true })
    assert.equal(closedCount, 1)
    assert.equal(urls.length, 2)
    assert.match(urls[1], /takeover=1/)
  } finally {
    client.disconnect()
  }
})
