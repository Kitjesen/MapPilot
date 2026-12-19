import type {
  InspectionFailurePolicy,
  InspectionRoute,
  InspectionRoutePoint,
  InspectionRouteRequest,
  InspectionRouteResponse,
  InspectionTaskCommandResponse,
  InspectionTaskStatusResponse,
  WaypointFailurePolicy,
  WaypointItemInput,
  WaypointLoopMode,
} from '../types'

export function normalizeRouteLoopMode(
  rawMode?: string | null,
  rawLoopCount?: number | null,
): WaypointLoopMode {
  const mode = typeof rawMode === 'string' ? rawMode.trim().toLowerCase() : ''
  if (mode === 'loop' || mode === 'repeat' || mode === 'patrol') return 'loop'
  if (mode === 'ping_pong' || mode === 'pingpong' || mode === 'shuttle' || mode === 'round_trip') return 'ping_pong'
  if (mode === 'return_home' || mode === 'return' || mode === 'home') return 'return_home'
  if (mode === 'once') return 'once'
  const count = typeof rawLoopCount === 'number' && Number.isFinite(rawLoopCount) ? Math.trunc(rawLoopCount) : 1
  return count === 0 || count > 1 ? 'loop' : 'once'
}

export function normalizeRouteLoopCount(
  rawLoopCount?: number | null,
  loopMode: WaypointLoopMode = 'once',
): number {
  if (loopMode === 'once' || loopMode === 'return_home') return 1
  const count = typeof rawLoopCount === 'number' && Number.isFinite(rawLoopCount) ? Math.floor(rawLoopCount) : 1
  return Math.max(0, count)
}

export interface RouteDraftPoint extends Partial<InspectionRoutePoint> {
  x: number
  y: number
  z: number
  pass_through?: boolean
  label?: string
  max_speed_mps?: number | null
}

export interface RouteDraftIdentity {
  mapId: string
  contentEpoch: number
}

export interface RouteDraft {
  identity: RouteDraftIdentity | null
  points: RouteDraftPoint[]
  source?: InspectionRoute
}

export interface RouteStartIntent {
  signature: string
  routeId: string
  requestId: string
}

export type OpenRouteTaskSelection =
  | { kind: 'none'; task: null }
  | { kind: 'one'; task: InspectionTaskStatusResponse }
  | { kind: 'ambiguous'; task: null }

export const EMPTY_ROUTE_DRAFT: RouteDraft = { identity: null, points: [] }

export function sameRouteDraftIdentity(
  left: RouteDraftIdentity | null,
  right: RouteDraftIdentity | null,
): boolean {
  return left?.mapId === right?.mapId && left?.contentEpoch === right?.contentEpoch
}

export function resolveRouteDraftIdentity(
  mapId: string | null,
  mapListEpoch: number | null | undefined,
  loadedCloudEpoch: number | null | undefined,
): RouteDraftIdentity | null {
  if (!mapId) return null
  const contentEpoch = loadedCloudEpoch ?? mapListEpoch
  if (!Number.isSafeInteger(contentEpoch) || Number(contentEpoch) < 0) return null
  return { mapId, contentEpoch: Number(contentEpoch) }
}

export function routeDraftFromSaved(route: InspectionRoute): RouteDraft {
  return {
    identity: resolveRouteDraftIdentity(route.map_id ?? null, route.map_content_epoch, undefined),
    points: route.points.map(point => ({ ...point })),
    source: route,
  }
}

export function routeDraftDistanceM(points: readonly RouteDraftPoint[]): number {
  let total = 0
  for (let i = 1; i < points.length; i += 1) {
    const a = points[i - 1], b = points[i]
    total += Math.hypot(b.x - a.x, b.y - a.y, b.z - a.z)
  }
  return total
}

export function routeDraftSignature(
  draft: RouteDraft,
  tolerance: number,
  name = '',
  loopCount?: number,
  loopMode?: WaypointLoopMode,
  failurePolicy?: WaypointFailurePolicy,
): string {
  return JSON.stringify({
    identity: draft.identity,
    points: draft.points,
    tolerance,
    name,
    sourceId: draft.source?.id,
    loopMode: loopMode ?? draft.source?.loop_mode,
    loopCount: loopCount ?? draft.source?.loop_count,
    failurePolicy: failurePolicy ?? draft.source?.failure_policy,
    maxRetries: draft.source?.max_retries,
  })
}

export function ensureRouteStartIntent(
  current: RouteStartIntent | null,
  signature: string,
  createRequestId: () => string,
  createRouteId: () => string,
): RouteStartIntent {
  return current?.signature === signature ? current : {
    signature,
    routeId: createRouteId(),
    requestId: createRequestId(),
  }
}

export function selectUniqueOpenRouteTask(
  tasks: InspectionTaskStatusResponse[],
): OpenRouteTaskSelection {
  const openTasks = tasks.filter(task => !task.terminal)
  if (openTasks.length === 0) return { kind: 'none', task: null }
  if (openTasks.length === 1) return { kind: 'one', task: openTasks[0] }
  return { kind: 'ambiguous', task: null }
}

export function appendRouteDraftPoint(
  draft: RouteDraft,
  identity: RouteDraftIdentity,
  point: RouteDraftPoint,
): RouteDraft {
  if (![point.x, point.y, point.z].every(Number.isFinite)) return draft
  if (!sameRouteDraftIdentity(draft.identity, identity)) return { identity, points: [point] }
  return { ...draft, identity, points: [...draft.points, point] }
}

export function appendAdhocRouteDraftPoint(
  draft: RouteDraft,
  identity: RouteDraftIdentity | null,
  point: RouteDraftPoint,
): RouteDraft {
  if (![point.x, point.y, point.z].every(Number.isFinite)) return draft
  if (identity) return appendRouteDraftPoint(draft, identity, point)
  if (draft.identity !== null) return { identity: null, points: [point] }
  return { ...draft, identity: null, points: [...draft.points, point] }
}

export function removeRouteDraftPoint(draft: RouteDraft, index: number): RouteDraft {
  if (index < 0 || index >= draft.points.length) return draft
  return { ...draft, points: draft.points.filter((_, pointIndex) => pointIndex !== index) }
}

export function updateRouteDraftPoint(
  draft: RouteDraft,
  index: number,
  patch: Partial<Pick<RouteDraftPoint, 'x' | 'y' | 'z' | 'yaw' | 'dwell' | 'pass_through' | 'label' | 'max_speed_mps'>>,
): RouteDraft {
  if (index < 0 || index >= draft.points.length) return draft
  const current = draft.points[index]
  const nextX = patch.x ?? current.x
  const nextY = patch.y ?? current.y
  const nextZ = patch.z ?? current.z
  if (![nextX, nextY, nextZ].every(Number.isFinite)) return draft
  const nextDwell = patch.dwell !== undefined
    ? (Number.isFinite(patch.dwell) ? Math.max(0, patch.dwell) : current.dwell)
    : current.dwell
  const points = [...draft.points]
  points[index] = {
    ...current,
    x: nextX,
    y: nextY,
    z: nextZ,
    ...(patch.yaw !== undefined ? { yaw: patch.yaw } : {}),
    ...(patch.dwell !== undefined ? { dwell: nextDwell } : {}),
    ...(patch.pass_through !== undefined ? { pass_through: patch.pass_through } : {}),
    ...(patch.label !== undefined ? { label: patch.label } : {}),
    ...(patch.max_speed_mps !== undefined ? { max_speed_mps: patch.max_speed_mps } : {}),
  }
  return { ...draft, points }
}

function weightedPointDist(a: { x: number; y: number; z: number }, b: { x: number; y: number; z: number }): number {
  const dz = (b.z - a.z) * 2.5
  return Math.hypot(b.x - a.x, b.y - a.y, dz)
}

export function optimizeRouteDraftOrder(
  draft: RouteDraft,
  start?: { x: number; y: number; z: number } | null,
  closedLoop = false,
): RouteDraft {
  const pts = draft.points
  if (pts.length <= 2) return draft
  const origin = start && [start.x, start.y, start.z].every(Number.isFinite) ? start : pts[0]
  const remaining = pts.map((_, idx) => idx)
  const order: number[] = []
  let cur = origin
  while (remaining.length > 0) {
    let bestPos = 0
    let bestDist = Infinity
    for (let i = 0; i < remaining.length; i += 1) {
      const d = weightedPointDist(cur, pts[remaining[i]])
      if (d < bestDist) {
        bestDist = d
        bestPos = i
      }
    }
    const chosen = remaining.splice(bestPos, 1)[0]
    order.push(chosen)
    cur = pts[chosen]
  }
  const routeCost = (seq: number[]) => {
    let total = weightedPointDist(origin, pts[seq[0]])
    for (let i = 1; i < seq.length; i += 1) {
      total += weightedPointDist(pts[seq[i - 1]], pts[seq[i]])
    }
    if (closedLoop && seq.length > 1) {
      total += weightedPointDist(pts[seq[seq.length - 1]], origin)
    }
    return total
  }
  let bestCost = routeCost(order)
  for (let pass = 0; pass < 16; pass += 1) {
    let improved = false
    for (let i = 0; i < order.length - 1; i += 1) {
      for (let j = i + 1; j < order.length; j += 1) {
        const candidate = [
          ...order.slice(0, i),
          ...order.slice(i, j + 1).reverse(),
          ...order.slice(j + 1),
        ]
        const cost = routeCost(candidate)
        if (cost + 1e-4 < bestCost) {
          order.splice(0, order.length, ...candidate)
          bestCost = cost
          improved = true
        }
      }
    }
    if (!improved) break
  }
  return { ...draft, points: order.map(idx => pts[idx]) }
}

export function buildWaypointMissionItems(
  points: readonly RouteDraftPoint[],
  defaultRadiusM: number,
): WaypointItemInput[] {
  return points
    .filter(point => point.enabled !== false)
    .map((point, index) => {
      const dwell = Math.max(0, Number(point.dwell ?? 0) || 0)
      const hasYaw = typeof point.yaw === 'number' && Number.isFinite(point.yaw)
      const isLast = index === points.length - 1
      const passThrough = point.pass_through !== undefined
        ? point.pass_through
        : (!isLast && dwell <= 0 && !hasYaw)
      return {
        id: point.id ?? `wp-${index + 1}`,
        label: point.label ?? '',
        x: point.x,
        y: point.y,
        z: point.z,
        yaw: hasYaw ? point.yaw : null,
        acceptance_radius_m: point.tolerance ?? defaultRadiusM,
        max_speed_mps: point.max_speed_mps ?? null,
        dwell_s: passThrough ? 0 : dwell,
        pass_through: passThrough,
      }
    })
}

export function moveRouteDraftPoint(
  draft: RouteDraft,
  index: number,
  direction: -1 | 1,
): RouteDraft {
  const target = index + direction
  if (index < 0 || index >= draft.points.length || target < 0 || target >= draft.points.length) {
    return draft
  }
  const points = [...draft.points]
  const [point] = points.splice(index, 1)
  points.splice(target, 0, point)
  return { ...draft, points }
}

export function buildInspectionRouteRequest(
  draft: RouteDraft,
  options: {
    id: string
    name: string
    tolerance: number
    loopMode?: WaypointLoopMode
    loopCount?: number
    failurePolicy?: InspectionFailurePolicy
  },
): InspectionRouteRequest {
  if (!draft.identity || draft.points.length < 2) {
    throw new Error('A route draft requires a map identity and at least two points')
  }
  const usedIds = new Set(draft.points.map(point => point.id))
  let nextPointNumber = 1
  const explicitMode = options.loopMode ?? (draft.source?.loop_mode ? normalizeRouteLoopMode(draft.source.loop_mode, draft.source.loop_count) : undefined)
  const effectiveMode = explicitMode ?? normalizeRouteLoopMode(undefined, options.loopCount ?? draft.source?.loop_count)
  const resolvedLoopCount = normalizeRouteLoopCount(options.loopCount ?? draft.source?.loop_count ?? 1, effectiveMode)
  return {
    id: draft.source?.id ?? options.id,
    name: options.name,
    map_id: draft.identity.mapId,
    map_content_epoch: draft.identity.contentEpoch,
    revision: (draft.source?.revision ?? 0) + 1,
    ...(explicitMode ? { loop_mode: explicitMode } : {}),
    loop_count: resolvedLoopCount,
    failure_policy: (options.failurePolicy ?? draft.source?.failure_policy ?? 'stop') as InspectionFailurePolicy,
    max_retries: draft.source?.max_retries ?? 0,
    points: draft.points.map(point => {
      let id = point.id
      if (id === undefined) {
        while (usedIds.has(`point-${nextPointNumber}`)) nextPointNumber += 1
        id = `point-${nextPointNumber++}`
      }
      return {
        id,
        x: point.x,
        y: point.y,
        z: point.z,
        yaw: point.yaw ?? null,
        tolerance: point.tolerance ?? options.tolerance,
        dwell: point.dwell ?? 0,
        action: point.action ?? '',
        enabled: point.enabled ?? true,
        ...(point.pass_through !== undefined ? { pass_through: point.pass_through } : {}),
      }
    }),
  }
}

export async function saveAndStartRouteDraft(
  request: InspectionRouteRequest,
  requestId: string,
  operations: {
    save: (value: InspectionRouteRequest) => Promise<InspectionRouteResponse>
    start: (
      routeId: string,
      options: { map_id: string; revision: number; request_id: string },
    ) => Promise<InspectionTaskCommandResponse>
    onSaved?: (route: { id: string; revision: number }) => void
  },
): Promise<InspectionTaskCommandResponse> {
  const saved = await operations.save(request)
  const route = {
    id: saved.route.id,
    revision: Math.max(1, Number(saved.route.revision ?? 1)),
  }
  operations.onSaved?.(route)
  return operations.start(route.id, {
    map_id: request.map_id,
    revision: route.revision,
    request_id: requestId,
  })
}
