import { useRef } from 'react'
import { Activity, Camera, CalendarDays, ClipboardList, Cpu, FileUp, Map, Plus, ShieldCheck } from 'lucide-react'
import type { Locale } from '../../i18n'
import styles from '../AgentConversation.module.css'
import { useSensorMonitor } from '../../hooks/useSensorMonitor.ts'

export function ComposerAdd({ locale, disabled, hasMap, onFiles, onPrompt, onCaptureSnapshot, capturingSnapshot = false }: {
  locale: Locale; disabled: boolean; hasMap: boolean; onFiles: () => void; onPrompt: (prompt: string) => void
  onCaptureSnapshot?: () => void; capturingSnapshot?: boolean
}) {
  const menu = useRef<HTMLDetailsElement>(null)
  const sensors = useSensorMonitor()
  const text = (en: string, zh: string) => locale === 'zh' ? zh : en
  const closeAndFocus = () => {
    if (menu.current) menu.current.open = false
    menu.current?.querySelector('summary')?.focus()
  }
  const pickPrompt = (prompt: string) => {
    closeAndFocus()
    onPrompt(prompt)
  }
  return <details ref={menu} className={`${styles.selectMenu} ${styles.addMenu}`} name="lingtu-menu"
    onToggle={event => {
      if (!event.currentTarget.open) return
      const element = event.currentTarget
      const composer = element.closest('form')!
      element.style.setProperty('--add-space', `${Math.max(0, composer.getBoundingClientRect().top - 16)}px`)
    }}
    onBlur={event => { if (event.relatedTarget && !event.currentTarget.contains(event.relatedTarget)) event.currentTarget.open = false }}
    onKeyDown={event => {
      if (disabled) return
      const element = event.currentTarget
      if (event.key === 'Escape') {
        event.preventDefault(); event.stopPropagation(); element.open = false
        element.querySelector('summary')?.focus()
      } else if (['ArrowDown', 'ArrowUp', 'Home', 'End'].includes(event.key)) {
        event.preventDefault(); element.open = true
        const items = [...element.querySelectorAll<HTMLButtonElement>('[role="menuitem"]')]
        const index = items.indexOf(document.activeElement as HTMLButtonElement)
        const next = event.key === 'Home' ? 0 : event.key === 'End' ? items.length - 1 : index < 0 ? event.key === 'ArrowUp' ? items.length - 1 : 0
          : (index + (event.key === 'ArrowDown' ? 1 : -1) + items.length) % items.length
        items[next]?.focus()
      }
    }}>
    <summary className={styles.iconButton} aria-label={text('Add content', '添加内容')} aria-haspopup="menu"
      aria-disabled={disabled} tabIndex={disabled ? -1 : 0} onClick={event => { if (disabled) event.preventDefault() }}>
      <Plus size={19} aria-hidden="true" />
    </summary>
    <div className={`${styles.selectPanel} ${styles.addPanel}`} role="menu" aria-label={text('Quick actions', '快捷操作')}>
      <div className={styles.menuHeading}>{text('Add', '添加')}</div>
      <button type="button" role="menuitem" disabled={disabled} onClick={() => {
        closeAndFocus()
        onFiles()
      }} data-tone="files"><FileUp className={styles.addIcon} size={15} aria-hidden="true" /><span><strong>{text('Files & images', '文件与图片')}</strong><small>{text('Attach to message', '添加到当前对话')}</small></span></button>
      {onCaptureSnapshot && <button type="button" role="menuitem" disabled={disabled || capturingSnapshot} onClick={() => {
        closeAndFocus()
        onCaptureSnapshot()
      }} data-tone="status"><Camera className={styles.addIcon} size={15} aria-hidden="true" /><span><strong>{text('Live view', capturingSnapshot ? '抓取中…' : '实时画面')}</strong><small>{text('Capture camera frame', '抓取当前相机画面')}</small></span></button>}
      {sensors && <button type="button" role="menuitem" disabled={disabled} data-tone="status" onClick={() => {
        if (menu.current) menu.current.open = false
        sensors('catalog', menu.current?.querySelector('summary') ?? undefined)
      }}><Cpu className={styles.addIcon} size={15} aria-hidden="true" /><span><strong>{text('Sensors', '传感器监测')}</strong><small>{text('Camera, radar & joints', '相机、雷达、惯导与关节')}</small></span></button>}
      <div className={styles.addSectionLabel}>{text('Quick prompts', '常用指令')}</div>
      <button type="button" role="menuitem" disabled={disabled} onClick={() => pickPrompt(text('Check the robot status and current task.', '显示机器人状态实时卡片。'))} data-tone="status">
        <Activity className={styles.addIcon} size={15} aria-hidden="true" /><span><strong>{text('Robot status', '机器人状态')}</strong><small>{text('Pose, task & link', '位置、任务与连接')}</small></span>
      </button>
      <button type="button" role="menuitem" disabled={disabled} onClick={() => pickPrompt(text('Prepare a draft plan for the task I describe next. Do not execute actions; present the plan first.', '请为我接下来描述的任务制定方案，先给出方案草稿，不执行动作。'))} data-tone="map">
        <ClipboardList className={styles.addIcon} size={15} aria-hidden="true" /><span><strong>{text('Draft plan', '制定方案')}</strong><small>{text('Review steps first', '先整理执行步骤')}</small></span>
      </button>
      <button type="button" role="menuitem" disabled={disabled} onClick={() => pickPrompt(text('Open the inspection schedule and prepare a routine draft for a saved route. Do not enable it until I confirm.', '打开巡检计划，为已保存路线准备计划草稿，确认后再启用。'))} data-tone="status">
        <CalendarDays className={styles.addIcon} size={15} aria-hidden="true" /><span><strong>{text('Inspection', '巡检计划')}</strong><small>{text('Draft route schedule', '安排路线与时间')}</small></span>
      </button>
      <button type="button" role="menuitem" disabled={disabled} onClick={() => pickPrompt(text('Explain the current safety and control state.', '说明当前安全和控制状态。'))} data-tone="safety">
        <ShieldCheck className={styles.addIcon} size={15} aria-hidden="true" /><span><strong>{text('Safety state', '安全状态')}</strong><small>{text('Control & stop status', '控制模式与急停状态')}</small></span>
      </button>
      {hasMap && <button type="button" role="menuitem" disabled={disabled} onClick={() => pickPrompt(text('Inspect this map and its navigation regions.', '检查当前地图与通行区域。'))} data-tone="map">
        <Map className={styles.addIcon} size={15} aria-hidden="true" /><span><strong>{text('Inspect map', '检查当前地图')}</strong><small>{text('Regions & no-go zones', '查看地图与禁行区')}</small></span>
      </button>}
    </div>
  </details>
}
