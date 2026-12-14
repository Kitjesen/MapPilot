import { lazy, Suspense, useState } from 'react'
import { Activity, Box } from 'lucide-react'
import styles from './SensorResult.module.css'
import { useImuMonitor } from '../../hooks/useImuMonitor.ts'
import { useSensorMonitor } from '../../hooks/useSensorMonitor.ts'
import { sensorCards } from '../../services/sensors.ts'
import { LiveCameraCard } from './LiveCameraCard'
import { formatJointLabel } from './sensorLabels.ts'

const Scene = lazy(() => import('../MapGalleryScene.tsx').then(module => ({ default: module.MapGalleryScene })))
const labels: Record<string, string> = { imu: 'IMU', joints: '关节', motors: '电机', voltages: '电源', lidar: '激光扫描', camera: '相机', navigation: '导航状态' }

export type JointMetricKey = 'position_rad' | 'torque_nm' | 'velocity_rad_s'

const METRIC_META: Record<JointMetricKey, { label: string; short: string; unit: string; scale: number; digits: number }> = {
  position_rad: { label: '位置 rad', short: '角度', unit: 'rad', scale: 2.6, digits: 2 },
  torque_nm: { label: '力矩 N·m', short: '力矩', unit: 'N·m', scale: 24, digits: 1 },
  velocity_rad_s: { label: '速度 rad/s', short: '速度', unit: 'rad/s', scale: 8, digits: 2 },
}

const LIMB_GROUPS = [
  { code: 'FL', title: '左前腿', joints: [['FL_hip_joint', '髋'], ['FL_thigh_joint', '大腿'], ['FL_calf_joint', '小腿']] as const },
  { code: 'FR', title: '右前腿', joints: [['FR_hip_joint', '髋'], ['FR_thigh_joint', '大腿'], ['FR_calf_joint', '小腿']] as const },
  { code: 'RL', title: '左后腿', joints: [['RL_hip_joint', '髋'], ['RL_thigh_joint', '大腿'], ['RL_calf_joint', '小腿']] as const },
  { code: 'RR', title: '右后腿', joints: [['RR_hip_joint', '髋'], ['RR_thigh_joint', '大腿'], ['RR_calf_joint', '小腿']] as const },
] as const

const fmt = (value: unknown, digits = 2) =>
  typeof value === 'number' && Number.isFinite(value) ? value.toFixed(digits) : '—'

const signedFmt = (value: unknown, digits = 2) => {
  if (typeof value !== 'number' || !Number.isFinite(value)) return '—'
  const fixed = value.toFixed(digits)
  return value > 0 ? `+${fixed}` : fixed
}

const object = (value: unknown): Record<string, unknown> =>
  value && typeof value === 'object' && !Array.isArray(value) ? value as Record<string, unknown> : {}

function formatStamp(stamp: unknown, includeDate = false): string {
  if (typeof stamp !== 'number' || !Number.isFinite(stamp)) return ''
  if (stamp > 1_000_000_000) {
    const date = new Date(stamp * 1000)
    const time = date.toLocaleTimeString('zh-CN', { hour12: false, hour: '2-digit', minute: '2-digit', second: '2-digit' })
    return includeDate ? `${date.toLocaleDateString('zh-CN')} ${time}` : time
  }
  return `${stamp.toFixed(1)} s`
}

const reviewLabels: Record<string, string> = {
  clear: '原位置已空出',
  appearance_changed: '原位置外观变化',
  blocked: '视线可能受阻',
  partial: '只看清部分区域',
  surface: '可见表面，物体未确认',
  unknown: '缺少有效深度',
  unresolved: '位置变化待确认',
}

function memoryCaption(view: Record<string, unknown>) {
  const details = [String(view.snapshot_id), formatStamp(view.ts, true)]
  if (view.archived) details.push('存档')
  if (object(view.verification).confirmed === true) details.push('当时已确认')
  const reviews = Array.isArray(view.reviews) ? view.reviews.map(object) : []
  for (const review of reviews) {
    const state = reviewLabels[String(review.state)]
    if (state) details.push(`${String(review.label)} ${state}`)
  }
  if (view.label_match === false && typeof view.image_score === 'number' && !reviews.length) {
    details.push('相似画面候选')
  }
  return details.filter(Boolean).join(' · ')
}

function barStyle(value: unknown, metric: JointMetricKey) {
  if (typeof value !== 'number' || !Number.isFinite(value)) return { width: '0%', left: '50%', tone: 'idle' }
  const ratio = Math.max(-1, Math.min(1, value / METRIC_META[metric].scale))
  const pct = Math.abs(ratio) * 50
  const tone = metric === 'torque_nm'
    ? (Math.abs(value) > 14 ? 'hot' : Math.abs(value) > 7 ? 'warm' : 'ok')
    : (value >= 0 ? 'pos' : 'neg')
  return {
    width: `${Math.max(pct, pct > 0 ? 3 : 0).toFixed(1)}%`,
    left: ratio >= 0 ? '50%' : `${(50 - pct).toFixed(1)}%`,
    tone,
  }
}

export function JointLimbDashboard({
  rows,
  metric,
  onMetricChange,
  activeChannelIds,
  channelColors,
  onToggleJoint,
}: {
  rows: Record<string, unknown>[]
  metric: JointMetricKey
  onMetricChange: (metric: JointMetricKey) => void
  activeChannelIds?: string[]
  channelColors?: Record<string, string>
  onToggleJoint?: (jointName: string, metric: JointMetricKey) => void
}) {
  const byName = new Map(rows.map(row => [String(row.name ?? row.id ?? ''), row]))
  const isQuadruped = LIMB_GROUPS.some(limb => limb.joints.some(([key]) => byName.has(key)))
  const meta = METRIC_META[metric]

  if (!isQuadruped) {
    return (
      <div className={styles.genericJointGrid}>
        {rows.map((row, index) => {
          const name = String(row.name ?? row.id ?? index)
          return (
            <div key={name} className={styles.genericJointTile}>
              <strong className={styles.genericJointName}>{formatJointLabel(name)}</strong>
              <div className={styles.genericMetrics}>
                <span><small>位置 rad</small><b>{fmt(row.position_rad, 2)}</b></span>
                <span><small>速度 rad/s</small><b>{fmt(row.velocity_rad_s, 2)}</b></span>
                <span><small>力矩 N·m</small><b>{fmt(row.torque_nm, 1)}</b></span>
              </div>
            </div>
          )
        })}
      </div>
    )
  }

  const channelSuffix = metric === 'position_rad' ? '位置 (rad)' : metric === 'torque_nm' ? '力矩 (N·m)' : '速度 (rad/s)'

  return (
    <div className={styles.limbDashboard}>
      <div className={styles.metricTabs} role="tablist" aria-label="关节指标切换">
        {(['position_rad', 'torque_nm', 'velocity_rad_s'] as const).map(key => (
          <button
            key={key}
            type="button"
            role="tab"
            aria-selected={metric === key}
            className={styles.metricTab}
            data-active={metric === key}
            onClick={() => onMetricChange(key)}
          >
            {METRIC_META[key].label}
          </button>
        ))}
      </div>
      <div className={styles.limbGrid}>
        {LIMB_GROUPS.map(limb => {
          const torques = limb.joints
            .map(([key]) => byName.get(key)?.torque_nm)
            .filter((v): v is number => typeof v === 'number' && Number.isFinite(v))
          const peakTorque = torques.length ? Math.max(...torques.map(Math.abs)) : null
          return (
            <div key={limb.code} className={styles.limbCard}>
              <div className={styles.limbHeader}>
                <strong>{limb.title}</strong>
                <span className={styles.limbCode}>{limb.code}</span>
                {metric !== 'torque_nm' && peakTorque !== null && (
                  <small className={styles.limbLoad} data-high={peakTorque > 12}>
                    {peakTorque.toFixed(1)} N·m
                  </small>
                )}
              </div>
              <div className={styles.limbRows}>
                {limb.joints.map(([jointKey, partLabel]) => {
                  const row = byName.get(jointKey)
                  const rawVal = row?.[metric]
                  const bar = barStyle(rawVal, metric)
                  const channelId = `${jointKey} · ${channelSuffix}`
                  const selected = activeChannelIds?.includes(channelId) ?? false
                  const dotColor = channelColors?.[channelId]
                  const content = (
                    <>
                      <span className={styles.partLabel}>
                        {onToggleJoint && <i className={styles.traceDot} data-on={selected} style={selected && dotColor ? { background: dotColor } : undefined} />}
                        {partLabel}
                      </span>
                      <span className={styles.barTrack} aria-hidden="true">
                        <i className={styles.barCenter} />
                        <b className={styles.barFill} data-tone={bar.tone} style={{ left: bar.left, width: bar.width }} />
                      </span>
                      <b className={styles.partValue}>{signedFmt(rawVal, meta.digits)}</b>
                    </>
                  )
                  return onToggleJoint ? (
                    <button
                      key={jointKey}
                      type="button"
                      className={styles.jointRowBtn}
                      aria-pressed={selected}
                      onClick={() => onToggleJoint(jointKey, metric)}
                      title={`${limb.title}${partLabel} (${meta.unit}) · 点击切换曲线`}
                    >
                      {content}
                    </button>
                  ) : (
                    <div key={jointKey} className={styles.jointRow} title={`${limb.title}${partLabel}: ${fmt(rawVal, 3)} ${meta.unit}`}>
                      {content}
                    </div>
                  )
                })}
              </div>
            </div>
          )
        })}
      </div>
    </div>
  )
}

const NAV_MODE_LABELS: Record<string, string> = {
  autonomy: '自主导航',
  teleop_avoid: '避障遥控',
  teleop: '纯遥控',
  estop: '急停锁定',
}

export function SensorResult({ result, monitorLink = true, showHeader = true, memoryImage }: {
  result: Record<string, unknown>; monitorLink?: boolean; showHeader?: boolean; memoryImage?: React.ReactNode
}) {
  const [open, setOpen] = useState(false)
  const [metric, setMetric] = useState<JointMetricKey>('position_rad')
  const monitor = useImuMonitor()
  const sensors = useSensorMonitor()
  const sensor = String(result.sensor ?? '')
  const history = result.source === 'visual_history' && Array.isArray(result.views) ? result.views.map(object) : []
  const values = object(result.values)
  const jointRows = Array.isArray(values.joints) ? values.joints.map(object) : []
  const motorRows = Array.isArray(values.motors) ? values.motors.map(object) : []
  const points = Array.isArray(result.points) && result.points.every(value => typeof value === 'number' && Number.isFinite(value)) ? result.points as number[] : []
  const image = typeof result.image_data_url === 'string' && result.image_data_url.startsWith('data:image/jpeg;base64,') ? result.image_data_url : ''
  const stampText = formatStamp(result.source_stamp_s)
  const navMode = typeof values.control_mode === 'string' ? (NAV_MODE_LABELS[values.control_mode] ?? values.control_mode) : ''
  const navBlockers = Array.isArray(values.blockers) ? values.blockers.filter((item): item is string => typeof item === 'string' && item.length > 0) : []
  const itemCount = jointRows.length || motorRows.length
  const monitorBtn = monitorLink && (sensor === 'imu' && monitor
    ? <button type="button" className={styles.actionBtn} onClick={monitor}>实时曲线</button>
    : sensor !== 'imu' && sensors
      ? sensorCards.filter(item => item.id === sensor).map(item => <button type="button" className={styles.actionBtn} key={item.id} onClick={() => sensors(item.id)}>实时面板</button>)
      : null)

  if (sensor === 'navigation' && !navBlockers.length && result.fresh !== false) {
    return (
      <div className={styles.inlinePills} aria-label="导航状态观测">
        {navMode && <span data-ok="true">{navMode}</span>}
        <span>链路就绪</span>
        {stampText && <small>{stampText}</small>}
      </div>
    )
  }

  return (
    <section className={`${styles.card} ${!showHeader ? styles.embedded : ''}`} aria-label={history.length ? '历史画面' : sensor ? `${labels[sensor] ?? sensor}观测` : '机器人能力'}>
      {showHeader && (
        <header className={styles.header}>
          <Activity size={14} />
          <strong>{history.length ? '历史画面' : labels[sensor] ?? '硬件通道'}</strong>
          {itemCount > 0 && <span className={styles.metaBadge}>{itemCount}</span>}
          {stampText && <span className={styles.stamp}>{stampText}</span>}
          <div className={styles.headerActions}>{monitorBtn}</div>
        </header>
      )}
      {result.sensors != null && (
        <div className={styles.capabilities}>
          {Object.entries(object(result.sensors)).map(([name, raw]) => {
            const item = object(raw)
            return (
              <span key={name} data-configured={item.configured === true}>
                {labels[name] ?? name} · {item.configured ? '就绪' : '未启用'}
                {typeof item.joint_count === 'number' ? ` ${item.joint_count}` : ''}
              </span>
            )
          })}
        </div>
      )}
      {sensor === 'imu' && (
        <div className={styles.imuGrid}>
          {([
            ['角速度', 'rad/s', values.angular_velocity_rad_s, 'xyz'],
            ['线加速度', 'm/s²', values.linear_acceleration_m_s2, 'xyz'],
            ['姿态四元数', '', values.orientation_world_to_body, 'wxyz'],
          ] as const).map(([label, unit, raw, axes]) => (
            <div key={label} className={styles.imuTile}>
              <header><strong>{label}</strong>{unit ? <small>{unit}</small> : null}</header>
              <div className={styles.imuAxes}>
                {axes.split('').map(axis => (
                  <span key={axis}><em>{axis.toUpperCase()}</em><b>{fmt(object(raw)[axis], 2)}</b></span>
                ))}
              </div>
            </div>
          ))}
        </div>
      )}
      {jointRows.length > 0 && (
        <JointLimbDashboard rows={jointRows} metric={metric} onMetricChange={setMetric} />
      )}
      {motorRows.length > 0 && (
        <div className={styles.motorGrid}>
          {motorRows.map((row, index) => {
            const online = row.online !== false
            const hasErr = Array.isArray(row.errors) && row.errors.length > 0
            return (
              <div key={index} className={styles.motorTile} data-warn={!online || hasErr}>
                <span className={styles.motorTop}>
                  <strong>M{String(row.id ?? index).padStart(2, '0')}</strong>
                  <i data-online={online} />
                </span>
                <b>{fmt(row.temperature_c, 1)} <small>°C</small></b>
              </div>
            )
          })}
        </div>
      )}
      {Array.isArray(values.volts) && (
        <div className={styles.motorGrid}>
          {values.volts.map((value, index) => (
            <div key={index} className={styles.motorTile}>
              <span className={styles.motorTop}><strong>CH{String(index).padStart(2, '0')}</strong></span>
              <b>{fmt(value, 2)} <small>V</small></b>
            </div>
          ))}
        </div>
      )}
      {memoryImage ?? (image && <img className={styles.image} src={image} alt={history.length ? '机器人历史画面' : '机器人相机快照'} />)}
      {history.length > 0 && <div className={styles.inlinePills}>
        {history.map(view => <span key={String(view.snapshot_id)}>{memoryCaption(view)}</span>)}
      </div>}
      {sensor === 'camera' && <LiveCameraCard />}
      {sensor === 'lidar' && (
        <>
          <p className={styles.summaryLine}>
            <Box size={13} />{String(result.point_count ?? '—')} 点{result.preview_sample === true ? ' · 抽样预览' : ''}
          </p>
          <button type="button" className={styles.actionBtn} onClick={() => setOpen(!open)}>
            {open ? '收起扫描' : '查看三维扫描'}
          </button>
          {open && (points.length ? (
            <div className={styles.viewer}>
              <Suspense fallback={<p role="status">正在加载扫描…</p>}>
                <Scene name="机器人 LiDAR 扫描" points={points} voxelScale={1} pointSize={2} opacity={1} ceiling={null} grid={false} gridStep={1} />
              </Suspense>
            </div>
          ) : <p>暂无可显示点云</p>)}
        </>
      )}
      {sensor === 'navigation' && (
        <div className={styles.inlinePills}>
          {navMode && <span data-ok="true">{navMode}</span>}
          {navBlockers.map(blocker => <span key={blocker} data-warn="true">{blocker}</span>)}
        </div>
      )}
      {result.fresh === false && <p role="status" className={styles.stale}>数据已过期</p>}
    </section>
  )
}
