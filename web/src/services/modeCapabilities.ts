import type { ProductName } from '../types/index.ts'

export interface ModeCapabilityInput {
  mode: ProductName | null | undefined
  activeMap: string | null | undefined
  exploreRoute?: 'live' | 'map' | null
  savedMapRelocalizeSupported?: boolean
  hasVisualServo?: boolean
  followActive?: boolean
}

export interface ModeCapabilities {
  /** Primary manual-control modes auto-open the teleop dock on entry. */
  autoOpenTeleop: boolean
  /** Autonomy modes label the teleop dock button as manual takeover. */
  teleopIsTakeover: boolean
  /** Single-point goal selection and navigation dispatch on a loaded map. */
  canPickSingleGoal: boolean
  /** Directed exploration point selection in explore mode. */
  canDirectExplore: boolean
  /** Multi-point inspection route authoring and execution (nav + loaded map). */
  canUseRoutes: boolean
  /** Person-following task entry (teleop_avoid standby or nav, or while active). */
  canFollow: boolean
  /** Saved-map relocalization popover and scene point pick. */
  canRelocalize: boolean
  /** Live map capture saving (map mode or live exploration). */
  canSaveLiveMap: boolean
  /** Top mode-bar stop-task exit back to teleop_avoid standby. */
  canStopTask: boolean
}

export function deriveModeCapabilities(input: ModeCapabilityInput): ModeCapabilities {
  const mode = input.mode ?? null
  const hasMap = Boolean(input.activeMap)
  const relocSupported = Boolean(input.savedMapRelocalizeSupported)
  const hasVisual = Boolean(input.hasVisualServo)
  const followActive = Boolean(input.followActive)

  const isTeleop = mode === 'teleop'
  const isTeleopAvoid = mode === 'teleop_avoid'
  const isMap = mode === 'map'
  const isNav = mode === 'nav'
  const isExplore = mode === 'explore'
  const isExploreMap = isExplore && input.exploreRoute === 'map'
  const isMaplessNav = isNav && !hasMap

  return {
    autoOpenTeleop: isTeleop || isTeleopAvoid || isMap,
    teleopIsTakeover: isNav || isExplore,
    canPickSingleGoal: isNav && !followActive,
    canDirectExplore: isExplore,
    canUseRoutes: isNav && hasMap,
    canFollow: followActive || (hasVisual && (isTeleopAvoid || isNav)),
    canRelocalize: hasMap && relocSupported && (isNav || isExploreMap),
    canSaveLiveMap: isMap || (isExplore && !isExploreMap),
    // In mapless follow auto-started from standby, "停止跟人" already restores standby.
    canStopTask: isMap || isExplore || (isNav && !(isMaplessNav && followActive)),
  }
}
