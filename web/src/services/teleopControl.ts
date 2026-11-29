import type { NavigationStatusResponse, ProductName } from '../types/index.ts'

export function supportsWebTeleop(product: ProductName | null | undefined): boolean {
  return product === 'map' || product === 'teleop' || product === 'teleop_avoid' || product === 'nav' || product === 'explore'
}

export function teleopAvoidanceActive(
  product: ProductName | null | undefined,
  sessionTeleopAvoid?: boolean | null,
): boolean {
  if (product === 'teleop') return false
  if (product === 'teleop_avoid' || product === 'nav' || product === 'explore') return true
  if (product === 'map') return sessionTeleopAvoid !== false
  return false
}

const HARD_SAFETY_HOLD_REASONS = new Set([
  'estop',
  'estop_latched',
  'native_estop_latched',
  'geofence_breach',
  'native_control_loop_unhealthy',
  'driver_not_ready',
  'native_endpoint_status_unavailable',
  'native_endpoint_status_missing_or_stale',
  'native_cmd_vel_publish_disabled',
  'native_control_authority_invalid',
  'native_active_cmd_source_invalid',
  'mode_switch_in_progress',
  'mode_switch_hold',
  'run_plan_missing',
])

function isHardSafetyHold(reason: string | null | undefined): boolean {
  if (!reason) return false
  const normalized = reason.trim().toLowerCase()
  return normalized.startsWith('geofence:') || HARD_SAFETY_HOLD_REASONS.has(normalized)
}

/** A takeover requires confirmation before autonomy resumes, not between manual inputs. */
export function teleopInputBlocked(
  product: ProductName | null,
  navigation: NavigationStatusResponse | null,
): boolean {
  if (!navigation || navigation.control.authority === 'UNKNOWN') return true
  if (navigation.motion.permission === 'ESTOPPED' || navigation.motion.permission === 'UNKNOWN') return true
  if (navigation.motion.permission === 'HELD'
    && (isHardSafetyHold(navigation.motion.reason) || isHardSafetyHold(navigation.control.reason))) {
    return true
  }
  if (product !== 'nav' && product !== 'explore') return navigation.control.resume_required

  // Operator takeover in nav/explore stays usable across autonomy, localization, and obstacle holds.
  const takeover = navigation.control.authority === 'OPERATOR'
    && Boolean(navigation.control.reason)
    && navigation.control.reason !== 'resume_required'
  return navigation.control.resume_required && !takeover
}

/** W3C standard layout: left stick translation, right stick yaw, L1/LB deadman. */
export function gamepadCommand(
  pad: Pick<Gamepad, 'connected' | 'mapping' | 'axes' | 'buttons'> | null,
  limits: { linearMps: number; yawRadS: number },
): { vxMps: number; vyMps: number; yawRps: number; deadman: boolean; neutral: boolean } | null {
  if (!pad?.connected || pad.mapping !== 'standard' || pad.axes.length < 3 || pad.buttons.length < 5) return null
  const axis = (value: number) => Math.abs(value) <= 0.15 ? 0 : Math.sign(value) * (Math.abs(value) - 0.15) / 0.85
  const forward = -axis(pad.axes[1])
  const lateral = -axis(pad.axes[0])
  const yaw = -axis(pad.axes[2])
  const length = Math.max(1, Math.hypot(forward, lateral))
  return {
    vxMps: forward / length * limits.linearMps,
    vyMps: lateral / length * limits.linearMps,
    yawRps: yaw * limits.yawRadS,
    deadman: pad.buttons[4].pressed,
    neutral: forward === 0 && lateral === 0 && yaw === 0,
  }
}
