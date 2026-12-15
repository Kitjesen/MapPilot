import type { MapFloorLevel } from '../goalPicking.ts'

export const MAX_EXPLODE_FLOORS = 8
export const DEFAULT_EXPLODE_GAP_M = 3.4
const TRANSITION_BELOW_M = 0.55
const TRANSITION_TOP_M = 0.05

/** Smooth cubic Hermite interpolation matching GLSL smoothstep(edge0, edge1, x). */
function smoothstep(edge0: number, edge1: number, x: number): number {
  const span = edge1 - edge0
  if (span <= 1e-6) return x >= edge1 ? 1 : 0
  const t = Math.max(0, Math.min(1, (x - edge0) / span))
  return t * t * (3 - 2 * t)
}

/**
 * Compute vertical display offset (meters) for a world elevation Z in Exploded Floor View.
 * Matches the GLSL implementation in heightColor.ts bit-for-bit so GPU clouds, trajectories,
 * robot pose, floorplates, and CPU ray picking stay strictly aligned.
 */
export function computeFloorExplodeOffset(
  worldZ: number,
  floors: readonly MapFloorLevel[] | undefined,
  explodeGap: number,
): number {
  if (!floors || floors.length < 2 || !Number.isFinite(explodeGap) || explodeGap <= 1e-4) {
    return 0
  }
  const count = Math.min(MAX_EXPLODE_FLOORS, floors.length)
  let shiftUnits = 0
  for (let i = 1; i < count; i++) {
    const fz = floors[i].z
    shiftUnits += smoothstep(fz - TRANSITION_BELOW_M, fz - TRANSITION_TOP_M, worldZ)
  }
  return shiftUnits * explodeGap
}

/**
 * Inverse of computeFloorExplodeOffset: recover physical world Z from a visually exploded Z.
 * Monotone increasing, so 10 bisection iterations achieve < 0.001 m accuracy.
 */
export function unexplodeWorldZ(
  visualZ: number,
  floors: readonly MapFloorLevel[] | undefined,
  explodeGap: number,
): number {
  if (!floors || floors.length < 2 || !Number.isFinite(explodeGap) || explodeGap <= 1e-4) {
    return visualZ
  }
  const maxShift = (Math.min(MAX_EXPLODE_FLOORS, floors.length) - 1) * explodeGap
  let lo = visualZ - maxShift
  let hi = visualZ
  for (let iter = 0; iter < 16; iter++) {
    const mid = 0.5 * (lo + hi)
    const mapped = mid + computeFloorExplodeOffset(mid, floors, explodeGap)
    if (mapped < visualZ) lo = mid
    else hi = mid
  }
  return 0.5 * (lo + hi)
}

/** Pack up to MAX_EXPLODE_FLOORS sorted floor elevations into a fixed Float32Array uniform. */
export function packFloorElevations(
  floors: readonly MapFloorLevel[] | undefined,
  target: Float32Array,
): number {
  const count = floors && floors.length >= 2 ? Math.min(MAX_EXPLODE_FLOORS, floors.length) : 0
  for (let i = 0; i < MAX_EXPLODE_FLOORS; i++) {
    target[i] = i < count ? floors![i].z : 1e6
  }
  return count
}

/** Shared GLSL helper mirroring computeFloorExplodeOffset for vertex shaders. */
export const FLOOR_EXPLODE_GLSL = `
float computeFloorExplodeOffset(float worldZ, float floorZs[${MAX_EXPLODE_FLOORS}], int floorCount, float explodeGap) {
  if (floorCount < 2 || explodeGap <= 0.0001) return 0.0;
  float shiftUnits = 0.0;
  for (int i = 1; i < ${MAX_EXPLODE_FLOORS}; i++) {
    if (i >= floorCount) break;
    float fz = floorZs[i];
    shiftUnits += smoothstep(fz - ${TRANSITION_BELOW_M.toFixed(2)}, fz - ${TRANSITION_TOP_M.toFixed(2)}, worldZ);
  }
  return shiftUnits * explodeGap;
}
`
