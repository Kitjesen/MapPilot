import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import test from 'node:test'

import type { ConversationSnapshot } from '../src/services/agentConversation.ts'
import { extractAgentRecipe } from '../src/services/agentRecipe.ts'

test('extractAgentRecipe ignores plain Q&A turns without tools, plans, or approvals', () => {
  const snapshot: ConversationSnapshot = {
    conversation_id: 'conv-1',
    turns: [{ turn_id: 't1', state: 'completed' }],
    messages: [
      { id: 'u1', seq: 1, role: 'user', text: '你好', turn_id: 't1' },
      { id: 'a1', seq: 2, role: 'assistant', text: '你好，我在。', turn_id: 't1' },
    ],
    approvals: [],
  }
  assert.equal(extractAgentRecipe(snapshot, 'zh'), null)
})

test('extractAgentRecipe builds stepped Recipe with intermediate summaries, 3D points, and inline approval', () => {
  const snapshot: ConversationSnapshot = {
    conversation_id: 'conv-2',
    turns: [{ turn_id: 't2', state: 'running', text: '检查状态后导航去北侧门口' }],
    messages: [
      { id: 'u2', seq: 1, role: 'user', text: '检查状态后导航去北侧门口', turn_id: 't2' },
      {
        id: 'tool-t2-c1',
        seq: 2,
        role: 'tool',
        kind: 'get_runtime_mode',
        text: JSON.stringify({ mode: 'nav', active_map: '903room_20261111_01' }),
        turn_id: 't2',
        metadata: { tool_call_id: 'c1', status: 'completed', activity_state: 'completed', duration_ms: 42 },
      },
      {
        id: 'tool-t2-c2',
        seq: 3,
        role: 'tool',
        kind: 'preview_navigation',
        text: JSON.stringify({ preview: { feasible: true, path_length_m: 2.35 } }),
        turn_id: 't2',
        metadata: {
          tool_call_id: 'c2',
          status: 'completed',
          activity_state: 'completed',
          arguments: { x: 1.5, y: 0.8, z: 0.3 },
          duration_ms: 120,
        },
      },
      {
        id: 'tool-t2-c3',
        seq: 4,
        role: 'tool',
        kind: 'start_navigation',
        text: '执行中',
        turn_id: 't2',
        metadata: {
          tool_call_id: 'c3',
          status: 'running',
          activity_state: 'awaiting',
          arguments: { x: 1.5, y: 0.8, z: 0.3 },
        },
      },
    ],
    approvals: [
      {
        approval_id: 'appr-c3',
        turn_id: 't2',
        tool_name: 'start_navigation',
        arguments: { x: 1.5, y: 0.8, z: 0.3 },
        state: 'pending',
      },
    ],
  }

  const recipe = extractAgentRecipe(snapshot, 'zh')
  assert.ok(recipe)
  assert.equal(recipe.title, '导航任务')
  assert.equal(recipe.state, 'awaiting')
  assert.equal(recipe.steps.length, 3)
  assert.equal(recipe.completedCount, 2)
  assert.equal(recipe.pendingApprovalsCount, 1)

  assert.equal(recipe.steps[0].title, '读取运行模式')
  assert.equal(recipe.steps[0].state, 'done')
  assert.match(recipe.steps[0].summary, /导航.*903room/)

  assert.equal(recipe.steps[1].title, '路径可行性预演')
  assert.equal(recipe.steps[1].state, 'done')
  assert.match(recipe.steps[1].summary, /路径可行.*2\.4 m/)

  assert.equal(recipe.steps[2].title, '导航前往目标')
  assert.equal(recipe.steps[2].state, 'awaiting')
  assert.equal(recipe.steps[2].approval?.approval_id, 'appr-c3')
  assert.deepEqual(recipe.steps[2].point, { x: 1.5, y: 0.8, z: 0.3, yaw: undefined, label: undefined })

  // Steps 2 & 3 share the same coordinate; 3D spatial markers dedupe to the latest awaiting pin.
  assert.equal(recipe.spatialPoints.length, 1)
  assert.equal(recipe.spatialPoints[0].stepIndex, 3)
  assert.equal(recipe.spatialPoints[0].state, 'awaiting')
})

test('extractAgentRecipe surfaces read-only ConversationPlan drafts with pending steps', () => {
  const snapshot: ConversationSnapshot = {
    conversation_id: 'conv-3',
    turns: [{ turn_id: 't3', state: 'completed' }],
    messages: [
      { id: 'u3', seq: 1, role: 'user', text: '先制定一个巡检方案', turn_id: 't3' },
      {
        id: 'a3',
        seq: 2,
        role: 'assistant',
        kind: 'plan',
        text: '方案草稿',
        turn_id: 't3',
        metadata: {
          plan: {
            title: '903 机房例行巡检',
            summary: '依次检查北侧入口与中心设备区',
            steps: [
              { title: '确认定位与运行模式', detail: '检查当前处于导航模式' },
              { title: '前往北侧检查点', detail: '预演路径并确认后出发' },
            ],
          },
        },
      },
    ],
    approvals: [],
  }

  const recipe = extractAgentRecipe(snapshot, 'zh')
  assert.ok(recipe)
  assert.equal(recipe.isDraftPlan, true)
  assert.equal(recipe.state, 'draft')
  assert.equal(recipe.title, '903 机房例行巡检')
  assert.equal(recipe.steps.length, 2)
  assert.equal(recipe.steps[0].state, 'pending')
  assert.equal(recipe.planMessageId, 'a3')
})

test('extractAgentRecipe skips trivial single read-only lookups without approvals', () => {
  const snapshot: ConversationSnapshot = {
    conversation_id: 'conv-readonly',
    turns: [{ turn_id: 't-ro', state: 'completed', text: '现在是什么模式' }],
    messages: [
      { id: 'u-ro', seq: 1, role: 'user', text: '现在是什么模式', turn_id: 't-ro' },
      {
        id: 'tool-ro-1',
        seq: 2,
        role: 'tool',
        kind: 'get_runtime_mode',
        text: JSON.stringify({ mode: 'nav', active_map: '903room_20261111_01' }),
        turn_id: 't-ro',
        metadata: { status: 'completed', activity_state: 'completed' },
      },
    ],
    approvals: [],
  }
  assert.equal(extractAgentRecipe(snapshot, 'zh'), null)
})

test('AgentRecipeOverlay and AgentConversation share Flowith frosted-glass surface tokens', () => {
  const css = readFileSync(new URL('../src/components/AgentRecipeOverlay.module.css', import.meta.url), 'utf8')
  const chatCss = readFileSync(new URL('../src/components/AgentConversation.module.css', import.meta.url), 'utf8')
  assert.match(css, /\.headerCard\s*\{[^}]*backdrop-filter:/s)
  assert.match(css, /\.stepCard\s*\{[^}]*backdrop-filter:/s)
  assert.match(css, /\.gateActions\s*\{/)
  assert.doesNotMatch(css, /-webkit-backdrop-filter/)
  assert.match(chatCss, /--chat-surface:\s*var\(--hud-surface-elevated\)/)
  assert.match(chatCss, /backdrop-filter:\s*blur\(26px\)\s*saturate\(165%\)/)
  assert.doesNotMatch(chatCss, /rgba\(7,\s*8,\s*11/)
})
