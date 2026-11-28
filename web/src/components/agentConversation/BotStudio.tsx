import { useEffect, useRef, useState, type CSSProperties } from 'react'
import { X } from 'lucide-react'
import { ModalShell } from '../Modal'
import { Bot, type BotState } from './Bot'
import { BOT_SHAPES, BOT_COLORS, type BotProfile } from '../../services/botProfile'
import type { BotShape } from '../../services/botShapes.ts'
import type { ConversationPermission } from '../../services/agentConversation'
import styles from './BotStudio.module.css'

const colors = Object.keys(BOT_COLORS) as BotProfile['color'][]
const colorRows = [colors.slice(0, 8), colors.slice(8)]
// Keep one animation family in the picker so eyes, blink timing, and motion stay consistent.
const shapeOptions: BotShape[] = [
  'grok-blob', 'grok-pebble', 'grok-bean', 'grok-egg', 'grok-squircle', 'grok-tablet', 'grok-capsule',
  'grok-cylinder', 'grok-hex', 'grok-gem', 'grok-crystal', 'grok-wedge', 'grok-shield', 'grok-dome',
  'grok-arch', 'grok-cloud', 'grok-teardrop', 'grok-leaf', 'grok-square', 'grok-sparkle', 'grok-clover',
  'grok-flower', 'grok-heart', 'grok-house', 'grok-star', 'grok-pumpkin',
]
const shapeScales: Partial<Record<BotShape, [number, number]>> = {
  'grok-blob': [1.38, 1.38], 'grok-pebble': [1.38, 1.38], 'grok-bean': [1.38, 1.38], 'grok-egg': [1.38, 1.38],
  'grok-squircle': [1.38, 1.38], 'grok-tablet': [1.34, 1.34], 'grok-capsule': [1.34, 1.44], 'grok-cylinder': [1.38, 1.38],
  'grok-hex': [1.38, 1.38], 'grok-gem': [1.38, 1.38], 'grok-crystal': [1.34, 1.38], 'grok-wedge': [1.38, 1.38],
  'grok-shield': [1.38, 1.38], 'grok-dome': [1.38, 1.38], 'grok-arch': [1.38, 1.38], 'grok-cloud': [1.34, 1.34],
  'grok-teardrop': [1.38, 1.38], 'grok-leaf': [1.38, 1.38], 'grok-square': [1.38, 1.38], 'grok-sparkle': [1.38, 1.38],
  'grok-clover': [1.38, 1.38], 'grok-flower': [1.38, 1.38], 'grok-heart': [1.38, 1.38], 'grok-house': [1.38, 1.38],
  'grok-star': [1.38, 1.38], 'grok-pumpkin': [1.38, 1.38],
}

export function BotStudio({ profile, state, permission = 'default', locked = false, embedded = false, onSave, onClose }: {
  profile: BotProfile
  state: BotState
  permission?: ConversationPermission
  locked?: boolean
  permissionsAvailable?: boolean
  embedded?: boolean
  onSave: (profile: BotProfile, permission: ConversationPermission) => boolean
  onClose: () => void
}) {
  const [draft, setDraft] = useState({ ...profile })
  const [look, setLook] = useState({ x: 0, y: 0 })
  const [greeting, setGreeting] = useState(false)
  const [error, setError] = useState('')
  const timer = useRef<ReturnType<typeof setTimeout> | undefined>(undefined)
  useEffect(() => () => clearTimeout(timer.current), [])

  const form = (
    <form className={embedded ? styles.embeddedLayout : styles.layout} onSubmit={event => {
      event.preventDefault()
      if (locked) return
      try { if (onSave(draft, permission)) onClose(); else setError('保存失败，请重试') }
      catch (reason) { setError(reason instanceof Error ? reason.message : '保存失败') }
    }}>
      <div className={embedded ? styles.embeddedBody : styles.scrollBody}>
        <section className={styles.preview} aria-label="助手预览">
          <button type="button" className={styles.stage} aria-label="和助手打招呼"
            onPointerMove={event => {
              if (event.pointerType !== 'mouse') return
              const bounds = event.currentTarget.getBoundingClientRect()
              setLook({ x: (event.clientX - bounds.left) / bounds.width * 2 - 1, y: (event.clientY - bounds.top) / bounds.height * 2 - 1 })
            }} onPointerLeave={() => setLook({ x: 0, y: 0 })}
            onClick={() => { clearTimeout(timer.current); setGreeting(true); timer.current = setTimeout(() => setGreeting(false), 700) }}>
            <Bot state={state} shape={draft.shape} color={draft.color} size={64} animated preview look={look} greeting={greeting} followPointer={false} />
          </button>
        </section>
        <section className={styles.settings} aria-label="助手外观设置">
          <label className={styles.nameField}>
            <input name="bot-name" aria-label="助手名称" placeholder="输入助手名称" maxLength={32} required value={draft.name} disabled={locked}
              onChange={event => setDraft({ ...draft, name: event.target.value })} />
          </label>
          <fieldset className={styles.shapeField} disabled={locked} aria-label="形象">
            <div className={styles.sectionHeading}><strong>形象</strong></div>
            <div className={styles.shapeLibrary}>
              <div className={styles.shapes}>{shapeOptions.map(shape => <button key={shape} type="button"
                aria-label={BOT_SHAPES[shape]} aria-pressed={draft.shape === shape} data-shape-option={shape}
                title={BOT_SHAPES[shape]} onClick={() => setDraft({ ...draft, shape })}>
                <span className={styles.shapeThumb} style={{ '--shape-scale-x': shapeScales[shape]?.[0] ?? 1, '--shape-scale-y': shapeScales[shape]?.[1] ?? 1 } as CSSProperties}><Bot state="idle" shape={shape} color={draft.color} size={48} animated={false} /></span>
              </button>)}</div>
            </div>
          </fieldset>
          <fieldset disabled={locked} aria-label="颜色">
            <div className={styles.sectionHeading}><strong>颜色</strong></div>
            <div className={styles.colors}>{colorRows.map((row, rowIndex) => <div className={styles.colorRow} key={rowIndex}>{row.map(color => <button key={color} type="button" data-color={color} style={{ backgroundColor: BOT_COLORS[color].fill }} aria-label={BOT_COLORS[color].label} title={BOT_COLORS[color].label} aria-pressed={draft.color === color} onClick={() => setDraft({ ...draft, color })} />)}</div>)}</div>
          </fieldset>
          <label className={styles.field}>
            <span className={styles.sectionHeading}><strong>角色定位</strong></span>
            <input type="text" name="bot-role" aria-label="角色定位" placeholder="例如：现场巡检、地图导航、设备维护" maxLength={80}
              value={draft.role ?? ''} disabled={locked}
              onChange={event => setDraft({ ...draft, role: event.target.value })} />
          </label>
          <label className={styles.field}>
            <span className={styles.sectionHeading}>
              <strong>角色说明</strong>
              <small className={styles.counter} aria-live="off">{(draft.instructions ?? '').length} / 1600</small>
            </span>
            <textarea name="bot-instructions" aria-label="角色说明" placeholder="输入职责与回复风格"
              rows={3} maxLength={1600} value={draft.instructions ?? ''} disabled={locked}
              onChange={event => setDraft({ ...draft, instructions: event.target.value })} />
          </label>
          {error && <p className={styles.error} role="alert">{error}</p>}
        </section>
      </div>
      <footer className={embedded ? styles.embeddedFooter : styles.footer}>
        {locked && <span className={styles.note}>当前不可修改</span>}
        <button type="button" onClick={onClose}>取消</button>
        <button className={styles.save} type="submit" disabled={locked}>保存</button>
      </footer>
    </form>
  )

  if (embedded) return form

  return <ModalShell open title="助手档案" onClose={onClose} className={styles.dialog}
    headerAction={<button className={styles.close} data-modal-cancel onClick={onClose} aria-label="关闭助手面板"><X size={18} /></button>}>
    {form}
  </ModalShell>
}
