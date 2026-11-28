import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { createRequire } from 'node:module'
import { fileURLToPath } from 'node:url'
import { runInNewContext } from 'node:vm'
import test from 'node:test'
import ts from 'typescript'
import * as botProfile from '../src/services/botProfile.ts'
import { DEFAULT_BOT_PROFILE, type BotProfile } from '../src/services/botProfile.ts'

const require = createRequire(import.meta.url)
const componentUrl = new URL('../src/components/agentConversation/BotStudio.tsx', import.meta.url)
const rawSource = readFileSync(componentUrl, 'utf8')
const source = ts.transpileModule(rawSource, {
  compilerOptions: { module: ts.ModuleKind.CommonJS, jsx: ts.JsxEmit.ReactJSX, target: ts.ScriptTarget.ES2022 },
}).outputText

type View = { type: unknown; props: Record<string, unknown> }
const walk = (node: unknown): View[] => {
  if (Array.isArray(node)) return node.flatMap(walk)
  if (!node || typeof node !== 'object' || !('props' in node)) return []
  const view = node as View
  return [view, ...walk(view.props.children)]
}

function mount(profile: BotProfile, options: { locked?: boolean; embedded?: boolean; onSave?: (p: BotProfile, permission: string) => boolean } = {}) {
  const states: unknown[] = []
  let cursor = 0
  const exports: Record<string, (props: unknown) => View> = {}
  runInNewContext(source, {
    exports,
    require: (name: string) => {
      if (name === 'react') {
        return {
          ...require('react'),
          useRef: (current: unknown) => ({ current }),
          useEffect() {},
          useState: (initial: unknown) => {
            const slot = cursor++
            if (!(slot in states)) states[slot] = typeof initial === 'function' ? initial() : initial
            return [states[slot], (value: unknown) => {
              states[slot] = typeof value === 'function' ? (value as (prev: unknown) => unknown)(states[slot]) : value
            }]
          },
        }
      }
      if (name.endsWith('/Modal')) {
        return { ModalShell: (props: Record<string, unknown>) => require('react').createElement('dialog', { open: true }, props.children) }
      }
      if (name.endsWith('/Bot')) return { Bot: () => null }
      if (name.endsWith('/services/botProfile') || name.endsWith('/services/botProfile.ts')) return botProfile
      if (name.endsWith('.css')) return { default: new Proxy({}, { get: (_target, key) => key }) }
      return require(name.startsWith('.') ? fileURLToPath(new URL(name, componentUrl)) : name)
    },
  })
  let closed = 0
  const render = () => {
    cursor = 0
    return exports.BotStudio({
      profile,
      state: 'idle',
      permission: 'default',
      locked: options.locked ?? false,
      embedded: options.embedded ?? false,
      onSave: options.onSave ?? (() => true),
      onClose: () => { closed++ },
    })
  }
  return { render, closed: () => closed }
}

test('BotStudio drops dead permission state and renders role and instructions editors', () => {
  assert.doesNotMatch(rawSource, /useState\(permission\)/)
  const saved: BotProfile[] = []
  const initial: BotProfile = { ...DEFAULT_BOT_PROFILE, id: 'inspection', name: '巡检助手', role: '现场巡检', instructions: '先汇报异常' }
  const h = mount(initial, { onSave: next => { saved.push(next); return true } })
  const first = h.render()
  const markup = require('react-dom/server').renderToStaticMarkup(first)
  assert.match(markup, /aria-label="角色定位"/)
  assert.match(markup, /maxLength="80"/)
  assert.match(markup, /aria-label="角色说明"/)
  assert.match(markup, /maxLength="1600"/)
  assert.match(markup, /5 \/ 1600/)

  const nodes = walk(first)
  const roleInput = nodes.find(node => node.type === 'input' && node.props['aria-label'] === '角色定位')!
  ;(roleInput.props.onChange as (e: unknown) => void)({ target: { value: '巡检与证据整理' } })
  const afterRole = h.render()
  const instructionsAfterRole = walk(afterRole).find(node => node.type === 'textarea' && node.props['aria-label'] === '角色说明')!
  ;(instructionsAfterRole.props.onChange as (e: unknown) => void)({ target: { value: '用简洁中文输出巡检结果，并标明风险等级。' } })

  const updated = h.render()
  const updatedMarkup = require('react-dom/server').renderToStaticMarkup(updated)
  assert.match(updatedMarkup, /20 \/ 1600/)
  const form = walk(updated).find(node => node.type === 'form')!
  ;(form.props.onSubmit as (e: unknown) => void)({ preventDefault() {} })
  assert.equal(saved.length, 1)
  assert.equal(saved[0].role, '巡检与证据整理')
  assert.equal(saved[0].instructions, '用简洁中文输出巡检结果，并标明风险等级。')
  assert.equal(h.closed(), 1)
})

test('BotStudio supports inline embedded mode without ModalShell and disables fields while locked', () => {
  const embedded = mount({ ...DEFAULT_BOT_PROFILE, role: '地图导航', instructions: '保持谨慎' }, { locked: true, embedded: true })
  const markup = require('react-dom/server').renderToStaticMarkup(embedded.render())
  assert.doesNotMatch(markup, /<dialog/)
  assert.match(markup, /aria-label="角色定位"[^>]*disabled=""/)
  assert.match(markup, /aria-label="角色说明"[^>]*disabled=""/)
})
