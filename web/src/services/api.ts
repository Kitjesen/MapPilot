import { dashboardFetch } from './observationMode.ts'
import type { RecordingSeriesQuery, RecordingSeriesResponse } from '../types/recordingSeries.ts'
import type { RecordingCameraFrame, RecordingSceneInfoResponse, RecordingSceneQuery, RecordingSceneResponse } from '../types/recordingScene.ts'
import type { StairAnnotation, StairListResponse } from '../types/stairs.ts'
import type { MapEditOperation, MapEditPreview, MapEditSource } from '../types/mapEdit.ts'
import { MapEditSaveUnconfirmed, mapEditWireOperations } from './mapEdit.ts'
import { decodePcdBuffer, fetchMapChunks, fetchMapPreview, type MapChunkFocus, type MapPcdLod } from './mapPreview.ts'
// Centralized API service layer for LingTu web dashboard
// All fetch() calls in one place.

import type {
  CameraMediaStatus,
  AppBootstrapResponse,
  AppCapabilitiesResponse,
  AppTrafficResponse,
  AgentTaskCancelResponse,
  AgentTaskStatusResponse,
  RecordingOperationResponse,
  RecordingStartConfig,
  RecordingDetailResponse,
  RecordingListResponse,
  RecordingStatusResponse,
  RecordingCatalogResponse,
  RecordingStreamsResponse,
  RecordingSummaryResponse,
  RecordingValidationResponse,
  RecordingEventsResponse,
  BlackboxStatusResponse,
  ClientLinks,
  CommandReceipt,
  ControlCommandResponse,
  DirectedExplorationResponse,
  DirectedExplorationTargetRequest,
  DynamicFilterResult,
  ExplorationStatusResponse,
  FollowTaskCommandResponse,
  FollowTaskRef,
  FollowTaskStatusResponse,
  GatewayErrorResponse,
  GoalCandidateRequest,
  GoalCandidateResponse,
  GoalSource,
  GoalTargetType,
  HealthResponse,
  InspectionCommandResponse,
  InspectionEvidenceDetailResponse,
  InspectionEvidenceListResponse,
  InspectionRoute,
  InspectionRouteListResponse,
  InspectionRouteRequest,
  InspectionRouteResponse,
  InspectionStatusResponse,
  InspectionTaskCommandResponse,
  InspectionTaskListResponse,
  InspectionTaskReportResponse,
  InspectionTaskStatusResponse,
  LeaseAction,
  LeaseResponse,
  LocalizationOperationResponse,
  LocationOperationResponse,
  LocationUpsertRequest,
  LocationsResponse,
  MapInfo,
  MapLifecycleResponse,
  MapListResponse,
  MultiPlanPreviewRequest,
  MultiPlanPreviewResponse,
  NavigationStatusResponse,
  NavigationDdsSnapshotResponse,
  NavigationTaskStatusQueryResponse,
  PathResponse,
  PlanPreviewRequest,
  PlanPreviewResponse,
  ProductFieldCheckRequest,
  ProductFieldCheckResponse,
  ReadinessResponse,
  RealRuntimeEvidenceLatestResponse,
  RoutecheckLatestResponse,
  RuntimeDataflowResponse,
  RuntimeDataflowSubscribeRequest,
  RuntimeDataflowSubscribeResponse,
  RuntimeDataflowTopicDetailResponse,
  SceneGraphResponse,
  SessionEvent,
  SlamStatusResponse,
  StateResponse,
  VisualServoMode,
  VisualServoRequest,
  WaypointItemInput,
  WaypointMissionCommandResponse,
  WaypointMissionRequest,
  WaypointMissionResponse,
} from '../types'
import { currentNavigationTaskStore } from './currentNavigationTask.ts'

export const WEB_CLIENT_ID = 'web-dashboard'

export function fetchMapStairs(map: string): Promise<StairListResponse> {
  return fetchJson(`/api/v1/maps/${encodeURIComponent(map)}/stairs`)
}

export async function saveMapStair(map: string, stair: StairAnnotation): Promise<StairListResponse> {
  const { id, name, content_epoch, frame_id, bounds, lower, upper } = stair
  const body = { name, content_epoch, frame_id, bounds, lower, upper }
  invalidateCoalesced('mapList')
  try {
    return await readJsonResponse(await dashboardFetch(`/api/v1/maps/${encodeURIComponent(map)}/stairs/${encodeURIComponent(id)}`, {
      method: 'PUT', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
    }))
  } finally {
    invalidateCoalesced('mapList')
  }
}

export async function deleteMapStair(map: string, id: string, epoch: number): Promise<StairListResponse> {
  invalidateCoalesced('mapList')
  try {
    return await readJsonResponse(await dashboardFetch(
      `/api/v1/maps/${encodeURIComponent(map)}/stairs/${encodeURIComponent(id)}?content_epoch=${epoch}`, { method: 'DELETE' },
    ))
  } finally {
    invalidateCoalesced('mapList')
  }
}

type CommandResponse = ControlCommandResponse | LeaseResponse

export interface SavedMapPointCloud {
  points: Float32Array
  frameId: string
  epoch: number | null
  mapName: string
  contentEpoch: number | null
  timestamp: number
  lod?: MapPcdLod
  colorRange?: { min: number; max: number } | null
  bounds?: { min: [number, number, number]; max: [number, number, number] } | null
  chunked?: boolean
  chunkCenter?: MapChunkFocus | null
  chunkSizeM?: number | null
}

export interface FetchSavedMapPointCloudOptions {
  lod?: MapPcdLod
  contentEpoch?: number | null
  signal?: AbortSignal
  focus?: MapChunkFocus | null
  streamChunks?: boolean
  chunkRadius?: number
  maxPoints?: number
}

let clientLinks: ClientLinks = {}

interface EarlyBootHandle {
  bootstrapPromise?: Promise<Response> | null
}

const STARTUP_COALESCE_MS = 2_000
type CoalescedKey = 'bootstrap' | 'mapList' | 'mapOperations'
interface CoalescedEntry {
  url: string
  fetchFn: typeof fetch | undefined
  expiresAt: number
  promise: Promise<unknown>
}
const coalescedReads = new Map<CoalescedKey, CoalescedEntry>()

export function invalidateCoalesced(...keys: CoalescedKey[]): void {
  for (const key of keys) coalescedReads.delete(key)
}

function coalescedRead<T>(key: CoalescedKey, url: string, loader: () => Promise<T>): Promise<T> {
  const currentFetch = globalThis.fetch
  const existing = coalescedReads.get(key)
  if (
    existing
    && existing.url === url
    && existing.fetchFn === currentFetch
    && (existing.expiresAt === Infinity || Date.now() < existing.expiresAt)
  ) {
    return existing.promise as Promise<T>
  }
  const promise = loader()
  const entry: CoalescedEntry = {
    url,
    fetchFn: currentFetch,
    expiresAt: Infinity,
    promise,
  }
  coalescedReads.set(key, entry)
  promise.then(
    () => {
      if (coalescedReads.get(key) === entry) {
        entry.expiresAt = Date.now() + STARTUP_COALESCE_MS
      }
    },
    (error) => {
      if (coalescedReads.get(key) === entry) {
        if (error instanceof GatewayApiError && error.statusCode === 503) {
          entry.expiresAt = Date.now() + STARTUP_COALESCE_MS
        } else {
          coalescedReads.delete(key)
        }
      }
    },
  )
  return promise
}

function withAbortSignal<T>(promise: Promise<T>, signal?: AbortSignal): Promise<T> {
  if (!signal) return promise
  if (signal.aborted) {
    return Promise.reject(signal.reason ?? new DOMException('Aborted', 'AbortError'))
  }
  return new Promise<T>((resolve, reject) => {
    const onAbort = () => reject(signal.reason ?? new DOMException('Aborted', 'AbortError'))
    signal.addEventListener('abort', onAbort, { once: true })
    promise.then(
      value => { signal.removeEventListener('abort', onAbort); resolve(value) },
      error => { signal.removeEventListener('abort', onAbort); reject(error) },
    )
  })
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null
}

function detailStrings(detail: unknown, key: string): string[] {
  if (!isRecord(detail)) return []
  const value = detail[key]
  if (!Array.isArray(value)) return []
  return value.filter((item): item is string => typeof item === 'string' && item.length > 0)
}

function commandSuffix(command?: CommandReceipt): string {
  const parts: string[] = []
  if (command?.replay) parts.push('重复请求已确认')
  return parts.length ? `（${parts.join(' ')}）` : ''
}

export class GatewayApiError extends Error {
  readonly statusCode: number
  readonly body?: GatewayErrorResponse
  readonly command?: CommandReceipt
  readonly errorCode?: string
  readonly detail?: unknown

  constructor(statusCode: number, body?: GatewayErrorResponse) {
    super(body?.message || body?.error || `HTTP ${statusCode}`)
    this.name = 'GatewayApiError'
    this.statusCode = statusCode
    this.body = body
    this.command = body?.command
    this.errorCode = body?.error
    this.detail = body?.detail
  }
}

export function isGatewayApiError(error: unknown): error is GatewayApiError {
  return error instanceof GatewayApiError
}

export function formatCommandAck(response: CommandResponse, label = '命令'): string {
  if (!response.ok) {
    return `${label}未接受${commandSuffix(response.command)}`
  }
  return `${label}已提交${commandSuffix(response.command)}`
}

export function formatCommandError(error: unknown, label = '命令失败'): string {
  if (isGatewayApiError(error)) {
    if (!error.body && [502, 503, 504].includes(error.statusCode)) {
      return `${label}：未确认（HTTP ${error.statusCode}）`
    }
    const message = error.body?.message || error.body?.error || error.message || `HTTP ${error.statusCode}`
    const blockers = detailStrings(error.detail, 'blockers')
    const advisories = detailStrings(error.detail, 'advisories')
    const reasonParts = [...blockers, ...advisories].slice(0, 2)
    const reason = reasonParts.length ? `（${reasonParts.join('、')}）` : ''
    return message === label ? `${label}${reason}` : `${label}：${message}${reason}`
  }
  if (error instanceof TypeError && /failed to fetch|networkerror|network request failed|load failed/i.test(error.message)) {
    return `${label}：网络中断`
  }
  if (error instanceof Error) {
    return `${label}：${error.message}`
  }
  return `${label}：${String(error)}`
}

async function readJsonResponse<T>(res: Response): Promise<T> {
  const text = await res.text()
  let data: unknown
  try {
    data = text ? JSON.parse(text) : undefined
  } catch {
    data = undefined
  }
  if (!res.ok) {
    const error = isRecord(data) ? data as unknown as GatewayErrorResponse : undefined
    throw new GatewayApiError(res.status, error)
  }
  return data as T
}

async function fetchJson<T>(url: string): Promise<T> {
  return readJsonResponse<T>(await dashboardFetch(url))
}

function setClientLinks(links?: ClientLinks | null): void {
  if (!links) return
  clientLinks = { ...clientLinks, ...links }
}

function apiPath(linkName: keyof ClientLinks, fallback: string): string {
  const link = clientLinks[linkName]
  if (!link) return fallback
  try {
    const url = new URL(link, window.location.origin)
    if (url.protocol === 'http:' || url.protocol === 'https:') {
      return `${url.pathname}${url.search}`
    }
  } catch {
    return link
  }
  return link
}

function locationDetailPath(name: string): string {
  const encoded = encodeURIComponent(name)
  const template = apiPath('location_detail', '/api/v1/locations/{name}')
  return template.includes('{name}')
    ? template.replace('{name}', encoded)
    : `/api/v1/locations/${encoded}`
}

function inspectionRouteDetailPath(routeId: string): string {
  const encoded = encodeURIComponent(routeId)
  const template = apiPath('inspection_route_detail', '/api/v1/inspection/routes/{route_id}')
  return template.includes('{route_id}')
    ? template.replace('{route_id}', encoded)
    : `/api/v1/inspection/routes/${encoded}`
}

function inspectionTaskPath(taskId: string): string {
  const encoded = encodeURIComponent(taskId)
  const template = apiPath('inspection_task_status', '/api/v1/inspection/tasks/{task_id}')
  return template.includes('{task_id}')
    ? template.replace('{task_id}', encoded)
    : `/api/v1/inspection/tasks/${encoded}`
}

function inspectionTaskReportPath(taskId: string): string {
  const encoded = encodeURIComponent(taskId)
  const template = apiPath(
    'inspection_task_report',
    '/api/v1/inspection/tasks/{task_id}/report',
  )
  return template.includes('{task_id}')
    ? template.replace('{task_id}', encoded)
    : '/api/v1/inspection/tasks/' + encoded + '/report'
}

function inspectionTaskActionPath(
  taskId: string,
  linkName: 'inspection_task_pause' | 'inspection_task_resume' | 'inspection_task_cancel',
  fallback: string,
): string {
  const encoded = encodeURIComponent(taskId)
  const template = apiPath(linkName, fallback)
  return template.includes('{task_id}')
    ? template.replace('{task_id}', encoded)
    : fallback.replace('{task_id}', encoded)
}

function inspectionEvidenceDetailPath(evidenceId: string): string {
  return `/api/v1/inspection/evidence/${encodeURIComponent(evidenceId)}`
}

export function inspectionEvidenceArtifactUrl(
  evidenceId: string,
  kind: 'rgb' | 'pose' | 'detections',
): string {
  return `${inspectionEvidenceDetailPath(evidenceId)}/artifacts/${encodeURIComponent(kind)}`
}

function mapNamedPath(linkName: keyof ClientLinks, fallback: string, name: string): string {
  const encoded = encodeURIComponent(name)
  const template = apiPath(linkName, fallback).replace(/%7Bname%7D/gi, '{name}')
  return template.includes('{name}')
    ? template.replace('{name}', encoded)
    : fallback.replace('{name}', encoded)
}

export function makeRequestId(prefix: string): string {
  if (globalThis.crypto?.randomUUID) {
    return `${prefix}-${globalThis.crypto.randomUUID()}`
  }
  return `${prefix}-${Date.now().toString(36)}-${Math.random().toString(36).slice(2)}`
}

function commandBody<T extends Record<string, unknown>>(
  prefix: string,
  body: T,
): T & { client_id: string; request_id: string } {
  return {
    ...body,
    client_id: WEB_CLIENT_ID,
    request_id: makeRequestId(prefix),
  }
}

async function postJson<T>(url: string, body?: unknown): Promise<T> {
  const res = await dashboardFetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: body === undefined ? undefined : JSON.stringify(body),
  })
  return readJsonResponse<T>(res)
}

async function readMapLifecycle(res: Response): Promise<MapLifecycleResponse> {
  const text = await res.text()
  let data: Record<string, unknown> = {}
  try {
    data = text ? JSON.parse(text) as Record<string, unknown> : {}
  } catch {
    data = {}
  }
  if (!res.ok || data.ok === false || data.success === false) {
    const message = typeof data.message === 'string'
      ? data.message
      : typeof data.error === 'string'
        ? data.error
        : `HTTP ${res.status}`
    throw new Error(message)
  }
  return data as MapLifecycleResponse
}

// --- App bootstrap / read APIs ---

export async function fetchAppBootstrap(): Promise<AppBootstrapResponse> {
  const url = apiPath('bootstrap', '/api/v1/app/bootstrap')
  const data = await coalescedRead('bootstrap', url, async () => {
    const boot = typeof window !== 'undefined'
      ? (window as Window & { __lingtuEarlyBoot?: EarlyBootHandle }).__lingtuEarlyBoot
      : undefined
    const earlyPromise = url === '/api/v1/app/bootstrap' ? boot?.bootstrapPromise ?? null : null
    if (earlyPromise && boot) {
      boot.bootstrapPromise = null
      try {
        return await readJsonResponse<AppBootstrapResponse>(await earlyPromise)
      } catch {
        // Retry via standard fetch if the early head pre-connect failed.
      }
    }
    return fetchJson<AppBootstrapResponse>(url)
  })
  setClientLinks(data.links)
  return data
}

export async function fetchCameraStatus(): Promise<CameraMediaStatus> {
  return fetchJson<CameraMediaStatus>('/api/v1/camera/status')
}

export async function fetchAppCapabilities(): Promise<AppCapabilitiesResponse> {
  const data = await fetchJson<AppCapabilitiesResponse>(apiPath('capabilities', '/api/v1/app/capabilities'))
  setClientLinks(data.links)
  return data
}

export async function fetchAppTraffic(url = '/api/v1/app/traffic'): Promise<AppTrafficResponse> {
  return fetchJson<AppTrafficResponse>(url)
}

export async function fetchState(): Promise<StateResponse> {
  return fetchJson<StateResponse>(apiPath('state', '/api/v1/state'))
}

export async function fetchHealth(): Promise<HealthResponse> {
  return fetchJson<HealthResponse>(apiPath('health', '/api/v1/health'))
}

export async function fetchReadiness(): Promise<ReadinessResponse> {
  return fetchJson<ReadinessResponse>(apiPath('readiness', '/api/v1/readiness'))
}

export async function fetchRoutecheckLatest(): Promise<RoutecheckLatestResponse> {
  return fetchJson<RoutecheckLatestResponse>(
    apiPath('routecheck_latest', '/api/v1/diagnostics/routecheck/latest'),
  )
}

export async function fetchRealRuntimeEvidenceLatest(): Promise<RealRuntimeEvidenceLatestResponse> {
  return fetchJson<RealRuntimeEvidenceLatestResponse>(
    apiPath('real_runtime_evidence_latest', '/api/v1/diagnostics/real-runtime-evidence/latest'),
  )
}

export async function fetchRuntimeDataflow(): Promise<RuntimeDataflowResponse> {
  return fetchJson<RuntimeDataflowResponse>(
    apiPath('runtime_dataflow', '/api/v1/runtime/dataflow'),
  )
}

export async function fetchRuntimeDataflowTopic(
  topic: string,
): Promise<RuntimeDataflowTopicDetailResponse> {
  const path = apiPath('runtime_dataflow_topic', '/api/v1/runtime/dataflow/topic')
  const sep = path.includes('?') ? '&' : '?'
  return fetchJson<RuntimeDataflowTopicDetailResponse>(
    `${path}${sep}${new URLSearchParams({ topic }).toString()}`,
  )
}

export async function subscribeRuntimeDataflow(
  request: RuntimeDataflowSubscribeRequest,
): Promise<RuntimeDataflowSubscribeResponse> {
  return postJson<RuntimeDataflowSubscribeResponse>(
    apiPath('runtime_dataflow_subscribe', '/api/v1/runtime/dataflow/subscribe'),
    {
      transport: 'gateway_sse',
      ...request,
    },
  )
}

export async function runProductFieldCheck(
  request: ProductFieldCheckRequest = {},
): Promise<ProductFieldCheckResponse> {
  return postJson<ProductFieldCheckResponse>(
    apiPath('field_check', '/api/v1/diagnostics/field-check'),
    {
      mode: 'simulation',
      ...request,
    },
  )
}

export async function fetchSceneGraph(): Promise<SceneGraphResponse> {
  return fetchJson<SceneGraphResponse>(apiPath('scene_graph', '/api/v1/scene_graph'))
}

export async function fetchPath(): Promise<PathResponse> {
  return fetchJson<PathResponse>(apiPath('path', '/api/v1/path'))
}

export async function fetchNavigationStatus(): Promise<NavigationStatusResponse> {
  return fetchJson<NavigationStatusResponse>(apiPath('navigation_status', '/api/v1/navigation/status'))
}

export async function fetchNavigationTaskStatus(
  taskId: string,
): Promise<NavigationTaskStatusQueryResponse> {
  const normalized = taskId.trim()
  if (!normalized) throw new Error('navigation_task_id_required')
  const encoded = encodeURIComponent(normalized)
  const template = apiPath(
    'navigation_task_status',
    '/api/v1/navigation/tasks/{task_id}',
  )
  return fetchJson<NavigationTaskStatusQueryResponse>(
    template.includes('{task_id}')
      ? template.replace('{task_id}', encoded)
      : `/api/v1/navigation/tasks/${encoded}`,
  )
}

export async function fetchNavigationDdsSnapshot(): Promise<NavigationDdsSnapshotResponse> {
  return fetchJson<NavigationDdsSnapshotResponse>(
    apiPath('navigation_dds_snapshot', '/api/v1/navigation/dds_snapshot'),
  )
}

export async function fetchLocations(mapId?: string, query?: string): Promise<LocationsResponse> {
  const search = new URLSearchParams()
  if (mapId) search.set('map_id', mapId)
  if (query) search.set('q', query)
  return fetchJson<LocationsResponse>(apiPath('locations', '/api/v1/locations') + (search.size ? `?${search}` : ''))
}

export async function fetchInspectionRoutes(mapId?: string | null): Promise<InspectionRouteListResponse> {
  const path = apiPath('inspection_routes', '/api/v1/inspection/routes')
  const query = mapId ? `?${new URLSearchParams({ map_id: mapId }).toString()}` : ''
  const data = await fetchJson<InspectionRouteListResponse>(`${path}${query}`)
  return {
    ...data,
    routes: data.routes.map(normalizeInspectionRoute),
  }
}

export async function fetchInspectionRoute(
  routeId: string,
  mapId?: string | null,
): Promise<InspectionRouteResponse> {
  const path = inspectionRouteDetailPath(routeId)
  const query = mapId ? `?${new URLSearchParams({ map_id: mapId }).toString()}` : ''
  const data = await fetchJson<InspectionRouteResponse>(`${path}${query}`)
  return {
    ...data,
    route: normalizeInspectionRoute(data.route),
  }
}

export async function saveInspectionRoute(
  request: InspectionRouteRequest,
): Promise<InspectionRouteResponse> {
  const data = await postJson<InspectionRouteResponse>(
    apiPath('inspection_routes', '/api/v1/inspection/routes'),
    request,
  )
  return {
    ...data,
    route: normalizeInspectionRoute(data.route),
  }
}

export async function deleteInspectionRoute(
  routeId: string,
  mapId?: string | null,
): Promise<InspectionCommandResponse> {
  const path = inspectionRouteDetailPath(routeId)
  const query = mapId ? `?${new URLSearchParams({ map_id: mapId }).toString()}` : ''
  const res = await dashboardFetch(`${path}${query}`, { method: 'DELETE' })
  return readJsonResponse<InspectionCommandResponse>(res)
}

export async function fetchInspectionTasks(
  options: {
    mapId?: string | null
    routeId?: string | null
    includeTerminal?: boolean
    limit?: number
  } = {},
): Promise<InspectionTaskListResponse> {
  const query = new URLSearchParams()
  if (options.mapId) query.set('map_id', options.mapId)
  if (options.routeId) query.set('route_id', options.routeId)
  if (options.includeTerminal === true) query.set('include_terminal', 'true')
  if (options.limit !== undefined) query.set('limit', String(options.limit))
  const path = apiPath('inspection_tasks', '/api/v1/inspection/tasks')
  return fetchJson<InspectionTaskListResponse>(
    query.size > 0 ? `${path}?${query.toString()}` : path,
  )
}

export async function fetchInspectionTask(
  taskId: string,
): Promise<InspectionTaskStatusResponse> {
  return fetchJson<InspectionTaskStatusResponse>(inspectionTaskPath(taskId))
}

export async function fetchInspectionTaskReport(
  taskId: string,
): Promise<InspectionTaskReportResponse> {
  return fetchJson<InspectionTaskReportResponse>(inspectionTaskReportPath(taskId))
}

export async function startInspectionTask(
  routeId: string,
  options: { map_id?: string | null; revision?: number | null; request_id?: string } = {},
): Promise<InspectionTaskCommandResponse> {
  return postJson<InspectionTaskCommandResponse>(
    apiPath('inspection_tasks', '/api/v1/inspection/tasks'),
    {
      route_id: routeId,
      map_id: options.map_id ?? null,
      revision: options.revision ?? 0,
      request_id: options.request_id ?? makeRequestId('inspection_start'),
    },
  )
}

export async function pauseInspectionTask(
  taskId: string,
): Promise<InspectionTaskCommandResponse> {
  return postJson<InspectionTaskCommandResponse>(
    inspectionTaskActionPath(
      taskId,
      'inspection_task_pause',
      '/api/v1/inspection/tasks/{task_id}/pause',
    ),
    {
      reason: 'operator_pause',
      request_id: makeRequestId('inspection_pause'),
    },
  )
}

export async function resumeInspectionTask(
  taskId: string,
): Promise<InspectionTaskCommandResponse> {
  return postJson<InspectionTaskCommandResponse>(
    inspectionTaskActionPath(
      taskId,
      'inspection_task_resume',
      '/api/v1/inspection/tasks/{task_id}/resume',
    ),
    {
      reason: 'operator_resume',
      request_id: makeRequestId('inspection_resume'),
    },
  )
}

export async function cancelInspectionTask(
  taskId: string,
): Promise<InspectionTaskCommandResponse> {
  return postJson<InspectionTaskCommandResponse>(
    inspectionTaskActionPath(
      taskId,
      'inspection_task_cancel',
      '/api/v1/inspection/tasks/{task_id}/cancel',
    ),
    {
      reason: 'operator_cancel',
      request_id: makeRequestId('inspection_cancel'),
    },
  )
}

export async function fetchInspectionStatus(): Promise<InspectionStatusResponse> {
  return fetchJson<InspectionStatusResponse>(
    apiPath('inspection_status', '/api/v1/inspection/status'),
  )
}

export async function fetchInspectionEvidence(limit = 12): Promise<InspectionEvidenceListResponse> {
  const boundedLimit = Math.min(100, Math.max(1, Math.trunc(limit)))
  return fetchJson<InspectionEvidenceListResponse>(
    `/api/v1/inspection/evidence?${new URLSearchParams({ limit: String(boundedLimit) }).toString()}`,
  )
}

export async function fetchInspectionEvidenceDetail(
  evidenceId: string,
): Promise<InspectionEvidenceDetailResponse> {
  return fetchJson<InspectionEvidenceDetailResponse>(inspectionEvidenceDetailPath(evidenceId))
}

export async function reviewInspectionEvidence(
  evidenceId: string,
  review: { verdict: 'normal' | 'anomaly' | 'inconclusive'; note?: string },
): Promise<InspectionEvidenceDetailResponse> {
  return postJson<InspectionEvidenceDetailResponse>(
    `${inspectionEvidenceDetailPath(evidenceId)}/review`, review,
  )
}

export async function saveLocation(body: LocationUpsertRequest): Promise<LocationOperationResponse> {
  return postJson<LocationOperationResponse>(
    apiPath('locations', '/api/v1/locations'),
    {
      ...body,
      source: body.source ?? 'web',
      client_id: body.client_id ?? WEB_CLIENT_ID,
      request_id: body.request_id ?? makeRequestId('location'),
    },
  )
}

export async function updateLocation(
  name: string,
  body: LocationUpsertRequest,
): Promise<LocationOperationResponse> {
  const res = await dashboardFetch(locationDetailPath(name), {
    method: 'PUT',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      ...body,
      name,
      source: body.source ?? 'web',
      client_id: body.client_id ?? WEB_CLIENT_ID,
      request_id: body.request_id ?? makeRequestId('location'),
    }),
  })
  return readJsonResponse<LocationOperationResponse>(res)
}

export async function deleteLocation(name: string): Promise<LocationOperationResponse> {
  const res = await dashboardFetch(locationDetailPath(name), { method: 'DELETE' })
  return readJsonResponse<LocationOperationResponse>(res)
}

// --- Navigation ---

export async function sendInstruction(text: string, runId?: string, controlOnly = false): Promise<ControlCommandResponse> {
  return postJson<ControlCommandResponse>(
    apiPath('instruction', '/api/v1/instruction'),
    commandBody('instruction', { text, control_only: controlOnly, ...(runId ? { run_id: runId } : {}) }),
  )
}

export async function getAgentTask(runId: string): Promise<AgentTaskStatusResponse> {
  return readJsonResponse<AgentTaskStatusResponse>(await dashboardFetch(
    `/api/v1/agent/runs/${encodeURIComponent(runId)}`,
    { signal: AbortSignal.timeout(5_000) },
  ))
}

export async function cancelAgentTask(runId: string): Promise<AgentTaskCancelResponse> {
  const body = commandBody('agent-cancel', {})
  return readJsonResponse<AgentTaskCancelResponse>(await dashboardFetch(
    `/api/v1/agent/runs/${encodeURIComponent(runId)}/cancel`,
    {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body),
      signal: AbortSignal.timeout(5_000),
    },
  ))
}

export interface SendGoalOptions {
  z?: number
  yaw?: number
  source?: GoalSource
  target_type?: GoalTargetType
  label?: string | null
  acceptance_radius_m?: number | null
  max_speed_mps?: number | null
  metadata?: Record<string, unknown>
}

export const DIRECTED_EXPLORATION_TTL_S = 30

export interface DirectedExplorationTargetOptions {
  z?: number
  ttl_s?: number
  reason?: string
  request_id?: string | null
}

export async function sendGoal(
  x: number,
  y: number,
  options: SendGoalOptions = {},
): Promise<ControlCommandResponse> {
  const response = await postJson<ControlCommandResponse>(
    apiPath('goal', '/api/v1/goal'),
    commandBody('goal', { x, y, ...options }),
  )
  currentNavigationTaskStore.trackAccepted(response)
  return response
}

export async function fetchExplorationStatus(): Promise<ExplorationStatusResponse> {
  return fetchJson<ExplorationStatusResponse>(apiPath('explore_status', '/api/v1/explore/status'))
}

export async function setDirectedExplorationTarget(
  x: number,
  y: number,
  options: DirectedExplorationTargetOptions = {},
): Promise<DirectedExplorationResponse> {
  // The Gateway schema forbids client_id here. Keep this body limited to the
  // explicit directed-exploration contract rather than using commandBody().
  const body: DirectedExplorationTargetRequest = {
    x,
    y,
    ...(typeof options.z === 'number' && Number.isFinite(options.z) ? { z: options.z } : {}),
    ttl_s: options.ttl_s ?? DIRECTED_EXPLORATION_TTL_S,
    reason: options.reason ?? 'web_scene_directed_explore',
    request_id: options.request_id ?? makeRequestId('directed-explore'),
  }
  return postJson<DirectedExplorationResponse>(apiPath('explore_directed', '/api/v1/explore/directed'), body)
}

export async function navigateClick(
  x: number,
  y: number,
  options: SendGoalOptions = {},
): Promise<ControlCommandResponse> {
  const response = await postJson<ControlCommandResponse>(
    apiPath('navigate_click', '/api/v1/navigate/click'),
    commandBody('navigate_click', { x, y, ...options }),
  )
  currentNavigationTaskStore.trackAccepted(response)
  return response
}

export async function constructGoalCandidate(
  request: GoalCandidateRequest,
): Promise<GoalCandidateResponse> {
  return postJson<GoalCandidateResponse>(
    apiPath('navigation_goal_candidate', '/api/v1/navigation/goal_candidate'),
    {
      preview: true,
      ...request,
    },
  )
}

export async function previewNavigationPlan(
  x: number,
  y: number,
  z = 0,
  acceptanceRadiusM: number | null = null,
): Promise<PlanPreviewResponse> {
  const body: PlanPreviewRequest = {
    x,
    y,
    z,
    acceptance_radius_m: acceptanceRadiusM,
  }
  return postJson<PlanPreviewResponse>(apiPath('navigation_plan', '/api/v1/navigation/plan'), body)
}

export async function previewMultiNavigationPlan(
  request: MultiPlanPreviewRequest,
): Promise<MultiPlanPreviewResponse> {
  return postJson<MultiPlanPreviewResponse>(
    apiPath('navigation_plan_multi', '/api/v1/navigation/plan/multi'),
    request,
  )
}

export async function fetchWaypointMission(): Promise<WaypointMissionResponse> {
  return fetchJson<WaypointMissionResponse>(
    apiPath('navigation_waypoints', '/api/v1/navigation/waypoints'),
  )
}

export async function startWaypointMission(
  request: WaypointMissionRequest,
): Promise<WaypointMissionCommandResponse> {
  return postJson<WaypointMissionCommandResponse>(
    apiPath('navigation_waypoints', '/api/v1/navigation/waypoints'),
    commandBody('waypoints_start', { ...request }),
  )
}

export async function appendWaypointMission(
  waypoints: WaypointItemInput[],
): Promise<WaypointMissionCommandResponse> {
  return postJson<WaypointMissionCommandResponse>(
    '/api/v1/navigation/waypoints/append',
    commandBody('waypoints_append', { waypoints }),
  )
}

export async function skipWaypointMission(): Promise<WaypointMissionCommandResponse> {
  return postJson<WaypointMissionCommandResponse>(
    '/api/v1/navigation/waypoints/skip',
    commandBody('waypoints_skip', {}),
  )
}

export async function jumpWaypointMission(
  targetIndex: number,
): Promise<WaypointMissionCommandResponse> {
  return postJson<WaypointMissionCommandResponse>(
    '/api/v1/navigation/waypoints/jump',
    commandBody('waypoints_jump', { target_index: targetIndex }),
  )
}

export async function pauseWaypointMission(): Promise<WaypointMissionCommandResponse> {
  return postJson<WaypointMissionCommandResponse>(
    '/api/v1/navigation/waypoints/pause',
    commandBody('waypoints_pause', {}),
  )
}

export async function resumeWaypointMission(): Promise<WaypointMissionCommandResponse> {
  return postJson<WaypointMissionCommandResponse>(
    '/api/v1/navigation/waypoints/resume',
    commandBody('waypoints_resume', {}),
  )
}

export async function cancelWaypointMission(): Promise<WaypointMissionCommandResponse> {
  return postJson<WaypointMissionCommandResponse>(
    '/api/v1/navigation/waypoints/cancel',
    commandBody('waypoints_cancel', {}),
  )
}

export async function sendStop(): Promise<ControlCommandResponse> {
  return postJson<ControlCommandResponse>(
    apiPath('stop', '/api/v1/stop'),
    commandBody('stop', {}),
  )
}

export async function resetEstop(): Promise<ControlCommandResponse> {
  return postJson<ControlCommandResponse>(
    apiPath('estop_reset', '/api/v1/estop/reset'),
    commandBody('estop_reset', {}),
  )
}

export async function cancelNavigation(reason = 'client_cancel'): Promise<ControlCommandResponse> {
  return postJson<ControlCommandResponse>(
    apiPath('navigation_cancel', '/api/v1/navigation/cancel'),
    commandBody('navigation_cancel', { reason }),
  )
}

export async function cancelNavigationTask(
  taskId: string,
  reason = 'web_operator_cancel',
): Promise<ControlCommandResponse> {
  const normalized = taskId.trim()
  if (!normalized) throw new Error('navigation_task_id_required')
  const encoded = encodeURIComponent(normalized)
  const template = apiPath(
    'navigation_task_cancel',
    '/api/v1/navigation/tasks/{task_id}/cancel',
  )
  const path = template.includes('{task_id}')
    ? template.replace('{task_id}', encoded)
    : `/api/v1/navigation/tasks/${encoded}/cancel`
  return postJson<ControlCommandResponse>(
    path,
    commandBody('navigation_task_cancel', { task_id: normalized, reason }),
  )
}

export async function pauseNavigationTask(
  taskId: string,
  reason = 'web_operator_pause',
): Promise<ControlCommandResponse> {
  const normalized = taskId.trim()
  if (!normalized) throw new Error('navigation_task_id_required')
  const encoded = encodeURIComponent(normalized)
  const template = apiPath(
    'navigation_task_pause',
    '/api/v1/navigation/tasks/{task_id}/pause',
  )
  const path = template.includes('{task_id}')
    ? template.replace('{task_id}', encoded)
    : `/api/v1/navigation/tasks/${encoded}/pause`
  return postJson<ControlCommandResponse>(
    path,
    commandBody('navigation_task_pause', { task_id: normalized, reason }),
  )
}

export async function resumeNavigationTask(
  taskId: string,
  reason = 'web_operator_resume',
): Promise<ControlCommandResponse> {
  const normalized = taskId.trim()
  if (!normalized) throw new Error('navigation_task_id_required')
  const encoded = encodeURIComponent(normalized)
  const template = apiPath(
    'navigation_task_resume',
    '/api/v1/navigation/tasks/{task_id}/resume',
  )
  const path = template.includes('{task_id}')
    ? template.replace('{task_id}', encoded)
    : `/api/v1/navigation/tasks/${encoded}/resume`
  return postJson<ControlCommandResponse>(
    path,
    commandBody('navigation_task_resume', { task_id: normalized, reason }),
  )
}

export async function sendMode(mode: 'manual' | 'autonomous' | 'estop'): Promise<ControlCommandResponse> {
  invalidateCoalesced('bootstrap')
  try {
    return await postJson<ControlCommandResponse>(
      apiPath('mode', '/api/v1/mode'),
      commandBody('mode', { mode }),
    )
  } finally {
    invalidateCoalesced('bootstrap')
  }
}

export async function sendVisualServo(
  mode: VisualServoMode,
  target?: string | null,
  targetId?: string | null,
  followTask?: FollowTaskRef | null,
  requireConfirmation?: boolean,
): Promise<ControlCommandResponse | FollowTaskCommandResponse> {
  const body: VisualServoRequest = {
    mode,
    target: mode === 'stop' ? null : target,
    target_id: mode === 'follow' ? targetId : null,
    ...(mode === 'follow' && requireConfirmation ? { require_confirmation: true } : {}),
    ...(mode === 'stop' && followTask
      ? {
          follow_task_id: followTask.follow_task_id,
          product_session_id: followTask.product_session_id,
        }
      : {}),
  }
  return postJson<ControlCommandResponse | FollowTaskCommandResponse>(
    apiPath('visual_servo', '/api/v1/visual_servo'),
    commandBody('visual_servo', body as unknown as Record<string, unknown>),
  )
}

export async function getFollowTask(task: FollowTaskRef): Promise<FollowTaskStatusResponse> {
  const followTaskId = task.follow_task_id.trim()
  const productSessionId = task.product_session_id.trim()
  if (!followTaskId) throw new Error('follow_task_id_required')
  if (!productSessionId) throw new Error('product_session_id_required')
  const query = new URLSearchParams({ product_session_id: productSessionId })
  return fetchJson<FollowTaskStatusResponse>(
    `/api/v1/follow/${encodeURIComponent(followTaskId)}?${query.toString()}`,
  )
}

export async function cancelFollowTask(
  task: FollowTaskRef,
  reason = 'web_operator_cancel',
): Promise<FollowTaskCommandResponse> {
  const followTaskId = task.follow_task_id.trim()
  const productSessionId = task.product_session_id.trim()
  if (!followTaskId) throw new Error('follow_task_id_required')
  if (!productSessionId) throw new Error('product_session_id_required')
  return postJson<FollowTaskCommandResponse>(
    `/api/v1/follow/${encodeURIComponent(followTaskId)}/cancel`,
    commandBody('follow_cancel', {
      product_session_id: productSessionId,
      reason,
    }),
  )
}

export interface FollowSelection {
  found: boolean
  confirmation_required?: boolean
  confirmed_target_id?: string
  terminal?: boolean
  reason?: string | null
  state?: string
  observation_sequence?: number
  source_ts?: number
  width?: number
  height?: number
  image?: string
  suggested_target_id?: string
  review_state?: 'reviewing' | 'ready' | 'unavailable'
  candidates?: Array<{ target_id: string; bbox: [number, number, number, number]; kind?: 'person' | 'non_person' | 'unknown'; reason?: string }>
}

export function getFollowSelection(task: FollowTaskRef, refresh = false): Promise<FollowSelection> {
  const query = new URLSearchParams({ product_session_id: task.product_session_id, refresh: String(refresh) })
  return fetchJson(`/api/v1/follow/${encodeURIComponent(task.follow_task_id)}/selection?${query}`)
}

export function confirmFollowTarget(task: FollowTaskRef, targetId: string, observationSequence: number): Promise<FollowTaskCommandResponse> {
  return postJson(`/api/v1/follow/${encodeURIComponent(task.follow_task_id)}/confirm`, commandBody('follow_confirm', {
    ...task, target_id: targetId, observation_sequence: observationSequence,
  }))
}

export async function updateLease(action: LeaseAction, ttl = 30): Promise<LeaseResponse> {
  invalidateCoalesced('bootstrap')
  try {
    return await postJson<LeaseResponse>(
      apiPath('lease', '/api/v1/lease'),
      commandBody('lease', { action, ttl }),
    )
  } finally {
    invalidateCoalesced('bootstrap')
  }
}

// --- SLAM ---

export async function fetchSlamStatus(): Promise<SlamStatusResponse> {
  return fetchJson<SlamStatusResponse>(apiPath('slam_status', '/api/v1/slam/status'))
}

// --- Maps ---

export async function fetchMapList(): Promise<MapListResponse> {
  const url = apiPath('maps', '/api/v1/slam/maps')
  return coalescedRead('mapList', url, async () =>
    readJsonResponse<MapListResponse>(await dashboardFetch(url, { cache: 'no-store' })),
  )
}

export async function fetchMaps(): Promise<MapInfo[]> {
  const data = await fetchMapList()
  return data.maps
}

export async function deleteMap(name: string): Promise<MapLifecycleResponse> {
  invalidateCoalesced('bootstrap', 'mapList', 'mapOperations')
  try {
    const res = await dashboardFetch(mapNamedPath('map_delete', '/api/v1/maps/{name}', name), {
      method: 'DELETE',
    })
    return await readMapLifecycle(res)
  } finally {
    invalidateCoalesced('bootstrap', 'mapList', 'mapOperations')
  }
}

export async function renameMap(oldName: string, newName: string): Promise<MapLifecycleResponse> {
  invalidateCoalesced('bootstrap', 'mapList', 'mapOperations')
  try {
    const res = await dashboardFetch(apiPath('map_rename', '/api/v1/map/rename'), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ old_name: oldName, new_name: newName }),
    })
    return await readMapLifecycle(res)
  } finally {
    invalidateCoalesced('bootstrap', 'mapList', 'mapOperations')
  }
}

export interface SaveMapResult extends MapLifecycleResponse {
  success: boolean | null
  name: string
  accepted?: boolean | null
  operation_id?: string | null
  operation?: MapSaveOperationStatus | null
  status?: string | null
  path?: string | null
  size?: string | null
  slam_profile?: string | null
  source?: string | null
  map_save_source?: string | null
  relocalization_supported?: boolean | null
  saved_map_relocalization_supported?: boolean | null
  global_relocalization_supported?: boolean | null
  restart_recovery_supported?: boolean | null
  recovery_method?: string | null
  warnings?: unknown[] | null
  dynamic_filter?: DynamicFilterResult | null
}

async function readLocalizationOperation(res: Response): Promise<LocalizationOperationResponse> {
  const text = await res.text()
  let data: Record<string, unknown> = {}
  try {
    data = text ? JSON.parse(text) as Record<string, unknown> : {}
  } catch {
    data = {}
  }
  if (!res.ok || data.ok === false || data.success === false) {
    const message = typeof data.message === 'string'
      ? data.message
      : typeof data.error === 'string'
        ? data.error
        : `HTTP ${res.status}`
    throw new Error(message)
  }
  return data as unknown as LocalizationOperationResponse
}

export interface MapSaveOperationStatus {
  created_at_ns?: number | null
  completed_at_ns?: number | null
  operation_id?: string | null
  map_id?: string | null
  name?: string | null
  state?: string | null
  phase?: string | null
  progress?: number | null
  reason_code?: string | null
  message?: string | null
  cancel_requested?: boolean | null
  source_saved?: boolean | null
  source_operation_id?: string | null
  processing?: {
    optimization?: MapSaveProcessingStep
    cleanup?: MapSaveProcessingStep
  } | null
}

export interface MapSaveProcessingStep {
  performed?: boolean
  success?: boolean
  reason_code?: string
}

export type MapSaveWaitResult =
  | { state: 'saved'; result: SaveMapResult }
  | { state: 'source_saved'; result: SaveMapResult & { operation_id: string } }
  | { state: 'pending'; result: SaveMapResult & { operation_id: string }; reason: 'timeout' | 'status_unavailable' }

export interface WaitForMapSaveOptions {
  until?: 'source' | 'ready'
  timeoutMs?: number
  pollIntervalMs?: number
  signal?: AbortSignal
  onProgress?: (result: SaveMapResult) => void
}

function mapSaveOperationPath(operationId: string, action?: 'retry' | 'cancel' | 'process' | 'reoptimize'): string {
  const encoded = encodeURIComponent(operationId)
  const fallback = `/api/v1/maps/operations/{operation_id}${action ? `/${action}` : ''}`
  const template = apiPath(
    action ? `map_operation_${action}` : 'map_operation_status',
    fallback,
  ).replace(/%7Boperation_id%7D/gi, '{operation_id}')
  return template.includes('{operation_id}')
    ? template.replace('{operation_id}', encoded)
    : fallback.replace('{operation_id}', encoded)
}

function mapSaveOperation(response: SaveMapResult): MapSaveOperationStatus {
  return isRecord(response.operation)
    ? response.operation as MapSaveOperationStatus
    : response
}

function mapSaveOperationId(response: SaveMapResult): string {
  const operation = mapSaveOperation(response)
  const value = response.operation_id ?? operation.operation_id
  return typeof value === 'string' ? value.trim() : ''
}

function mapSaveState(response: SaveMapResult): string {
  const operation = mapSaveOperation(response)
  const value = operation.state ?? response.status
  return typeof value === 'string' ? value.trim().toUpperCase() : ''
}

export class MapSaveError extends Error {
  result: SaveMapResult

  constructor(message: string, result: SaveMapResult) {
    super(message)
    this.result = result
  }
}

function mapSaveFailure(response: SaveMapResult, state: string): MapSaveError {
  const operation = mapSaveOperation(response)
  const message = operation.message ?? response.message
  const reason = operation.reason_code ?? response.reason_code
  return new MapSaveError(
    typeof message === 'string' && message.trim()
      ? message
      : `Map save ${state.toLowerCase()}${reason ? `: ${String(reason)}` : ''}`,
    response,
  )
}

async function readMapSaveResponse(response: Response): Promise<SaveMapResult> {
  let result: SaveMapResult
  try {
    result = await response.json() as SaveMapResult
  } catch {
    throw new Error(`地图保存响应无法解析（HTTP ${response.status}）`)
  }
  if (!response.ok || result.ok === false || result.success === false) {
    throw mapSaveFailure(result, mapSaveState(result) || 'FAILED')
  }
  return result
}

function waitDelay(delayMs: number, signal?: AbortSignal): Promise<void> {
  if (signal?.aborted) return Promise.reject(new DOMException('Map save wait aborted', 'AbortError'))
  return new Promise((resolve, reject) => {
    const onAbort = () => {
      globalThis.clearTimeout(timer)
      reject(new DOMException('Map save wait aborted', 'AbortError'))
    }
    const timer = globalThis.setTimeout(() => {
      signal?.removeEventListener('abort', onAbort)
      resolve()
    }, delayMs)
    signal?.addEventListener('abort', onAbort, { once: true })
  })
}

export async function saveMap(name: string, autoProcess = true): Promise<SaveMapResult> {
  invalidateCoalesced('bootstrap', 'mapList', 'mapOperations')
  try {
    const res = await dashboardFetch(apiPath('map_save', '/api/v1/map/save'), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ name, auto_process: autoProcess }),
    })
    return await readMapSaveResponse(res)
  } finally {
    invalidateCoalesced('bootstrap', 'mapList', 'mapOperations')
  }
}

export async function fetchMapSaveOperation(operationId: string, signal?: AbortSignal): Promise<SaveMapResult> {
  return readJsonResponse<SaveMapResult>(await dashboardFetch(mapSaveOperationPath(operationId), { signal }))
}

export interface MapSaveOperationList {
  operations: MapSaveOperationStatus[]
  ts: number
}

export async function fetchMapSaveOperations(signal?: AbortSignal): Promise<MapSaveOperationList> {
  if (signal?.aborted) {
    throw signal.reason ?? new DOMException('Aborted', 'AbortError')
  }
  const url = apiPath('map_operations', '/api/v1/maps/operations')
  return withAbortSignal(
    coalescedRead('mapOperations', url, async () =>
      readJsonResponse<MapSaveOperationList>(await dashboardFetch(url)),
    ),
    signal,
  )
}

export async function retryMapSaveOperation(operationId: string): Promise<SaveMapResult> {
  invalidateCoalesced('mapList', 'mapOperations')
  try {
    return await readMapSaveResponse(await dashboardFetch(mapSaveOperationPath(operationId, 'retry'), {
      method: 'POST',
    }))
  } finally {
    invalidateCoalesced('mapList', 'mapOperations')
  }
}

export async function cancelMapSaveOperation(operationId: string): Promise<SaveMapResult> {
  invalidateCoalesced('mapList', 'mapOperations')
  try {
    return await readMapSaveResponse(await dashboardFetch(mapSaveOperationPath(operationId, 'cancel'), {
      method: 'POST',
    }))
  } finally {
    invalidateCoalesced('mapList', 'mapOperations')
  }
}

export async function processMapSaveOperation(operationId: string): Promise<SaveMapResult> {
  invalidateCoalesced('mapList', 'mapOperations')
  try {
    return await readMapSaveResponse(await dashboardFetch(mapSaveOperationPath(operationId, 'process'), {
      method: 'POST',
    }))
  } finally {
    invalidateCoalesced('mapList', 'mapOperations')
  }
}

export async function reoptimizeMapSaveOperation(
  operationId: string,
  requestId = makeRequestId('map-reoptimize'),
): Promise<SaveMapResult> {
  invalidateCoalesced('mapList', 'mapOperations')
  try {
    return await readMapSaveResponse(await dashboardFetch(mapSaveOperationPath(operationId, 'reoptimize'), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ request_id: requestId }),
    }))
  } finally {
    invalidateCoalesced('mapList', 'mapOperations')
  }
}

export function mapSaveSourceUrl(operationId: string): string {
  return `/api/v1/maps/operations/${encodeURIComponent(operationId)}/source/pcd`
}

export async function waitForMapSaveOperation(
  admission: SaveMapResult,
  options: WaitForMapSaveOptions = {},
): Promise<MapSaveWaitResult> {
  const initialState = mapSaveState(admission)
  if (['FAILED', 'CANCELLED', 'CANCELED'].includes(initialState)
    && !(options.until === 'source' && mapSaveOperation(admission).source_saved === true)) {
    throw mapSaveFailure(admission, initialState)
  }
  if (initialState === 'SUCCEEDED') return { state: 'saved', result: { ...admission, success: true } }
  const operationId = mapSaveOperationId(admission)
  if (!operationId && admission.success === true) return { state: 'saved', result: admission }
  if (!operationId) {
    throw new Error('Map save was accepted without an operation_id')
  }
  if (options.until === 'source' && mapSaveOperation(admission).source_saved === true) {
    return { state: 'source_saved', result: { ...admission, operation_id: operationId } }
  }
  const timeoutMs = Math.max(1, options.timeoutMs ?? 360_000)
  const pollIntervalMs = Math.max(0, options.pollIntervalMs ?? 750)
  const deadline = Date.now() + timeoutMs
  let last = admission
  const pending = (reason: 'timeout' | 'status_unavailable'): MapSaveWaitResult => ({
    state: 'pending', reason,
    result: { ...last, name: last.name || admission.name, success: null, operation_id: operationId },
  })
  options.onProgress?.(last)

  let transientErrors = 0
  while (Date.now() <= deadline) {
    if (options.signal?.aborted) {
      throw new DOMException('Map save wait aborted', 'AbortError')
    }
    try {
      last = { ...admission, ...await fetchMapSaveOperation(operationId, options.signal) }
      transientErrors = 0
    } catch (error) {
      if (options.signal?.aborted) throw error
      if (error instanceof GatewayApiError && error.statusCode >= 400 && error.statusCode < 500 && error.statusCode !== 408 && error.statusCode !== 429) {
        throw error
      }
      transientErrors += 1
      if (transientErrors >= 3) return pending('status_unavailable')
      await waitDelay(Math.min(pollIntervalMs, Math.max(0, deadline - Date.now())), options.signal)
      continue
    }
    options.onProgress?.(last)
    const state = mapSaveState(last)
    if (state === 'SUCCEEDED') {
      invalidateCoalesced('bootstrap', 'mapList', 'mapOperations')
      return { state: 'saved', result: {
        ...admission,
        ...last,
        success: true,
        accepted: true,
        operation_id: operationId,
        name: last.name || admission.name,
      } }
    }
    if (options.until === 'source' && mapSaveOperation(last).source_saved === true) {
      return { state: 'source_saved', result: { ...last, name: last.name || admission.name, operation_id: operationId } }
    }
    if (state === 'FAILED' || state === 'CANCELLED' || state === 'CANCELED') {
      throw mapSaveFailure(last, state)
    }
    if (state && state !== 'WAITING_SNAPSHOT' && state !== 'QUEUED' && state !== 'RUNNING' && state !== 'CAPTURED') {
      throw new Error(`Map save returned unknown operation state: ${state}`)
    }
    if (Date.now() >= deadline) break
    await waitDelay(Math.min(pollIntervalMs, Math.max(0, deadline - Date.now())), options.signal)
  }
  return pending('timeout')
}

export async function importPcdMap(
  name: string,
  sourcePath: string,
  voxelSize = 0,
): Promise<MapLifecycleResponse> {
  invalidateCoalesced('bootstrap', 'mapList', 'mapOperations')
  try {
    const res = await dashboardFetch(apiPath('map_import_pcd', '/api/v1/maps/import_pcd'), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ name, source_path: sourcePath, voxel_size: voxelSize }),
    })
    return await readMapLifecycle(res)
  } finally {
    invalidateCoalesced('bootstrap', 'mapList', 'mapOperations')
  }
}

export async function cropMap(
  name: string,
  bounds: Record<string, unknown>,
): Promise<MapLifecycleResponse> {
  invalidateCoalesced('mapList')
  try {
    const res = await dashboardFetch(mapNamedPath('map_crop', '/api/v1/maps/{name}/crop', name), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ bounds }),
    })
    return await readMapLifecycle(res)
  } finally {
    invalidateCoalesced('mapList')
  }
}

export async function markMapZone(
  name: string,
  body: Record<string, unknown>,
): Promise<MapLifecycleResponse> {
  invalidateCoalesced('mapList')
  try {
    const res = await dashboardFetch(mapNamedPath('map_mark_zone', '/api/v1/maps/{name}/mark_zone', name), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body),
    })
    return await readMapLifecycle(res)
  } finally {
    invalidateCoalesced('mapList')
  }
}

export interface EditedMapResponse extends MapLifecycleResponse {
  build_options?: Record<string, unknown>
  content_epoch?: number
  saved_rays_preserved?: boolean
  point_count?: number
  removed_points?: number
  /** Local review responses explicitly distinguish sampled-only counts. */
  point_count_scope?: 'preview_sample'
}

export async function previewEditedMap(source: MapEditSource, operations: readonly MapEditOperation[], signal?: AbortSignal): Promise<MapEditPreview> {
  const res = await dashboardFetch(mapNamedPath('map_edit_preview', '/api/v1/maps/{name}/edit_preview', source.name), {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, signal,
    body: JSON.stringify({ expected_source_content_epoch: source.contentEpoch, operations: mapEditWireOperations(operations) }),
  })
  const data = await res.json()
  if (!res.ok || !(data.ok || data.success)) throw new Error(data.message || '清洗预览失败')
  const validPoints = (value: unknown): value is number[] => Array.isArray(value) && value.length % 3 === 0 && value.every(Number.isFinite)
  if (data.source_content_epoch !== source.contentEpoch || data.frame_id !== source.frameId
    || !validPoints(data.preview_points) || !validPoints(data.preview_removed)
    || !Number.isSafeInteger(data.point_count) || data.point_count < 0
    || !Number.isSafeInteger(data.removed_points) || data.removed_points < 0
    || typeof data.preview_sample !== 'boolean') throw new Error('清洗预览与当前地图不匹配，请重新加载地图。')
  return data as MapEditPreview
}

export async function saveEditedMap(source: Pick<MapEditSource, 'name' | 'contentEpoch'>, name: string, operations: readonly MapEditOperation[]): Promise<EditedMapResponse> {
  invalidateCoalesced('bootstrap', 'mapList', 'mapOperations')
  let res: Response
  try {
    res = await dashboardFetch(mapNamedPath('map_save_as', '/api/v1/maps/{name}/save_as', source.name), {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ name, expected_source_content_epoch: source.contentEpoch,
        operations: mapEditWireOperations(operations) }),
    })
  } catch { throw new MapEditSaveUnconfirmed() }
  try { return await readMapLifecycle(res) as EditedMapResponse }
  catch (reason) { if (res.ok) throw new MapEditSaveUnconfirmed(); throw reason }
  finally { invalidateCoalesced('bootstrap', 'mapList', 'mapOperations') }
}

export async function buildMapOctomap(name: string, options?: Record<string, unknown>): Promise<MapLifecycleResponse> {
  invalidateCoalesced('mapList')
  try {
    const res = await dashboardFetch(mapNamedPath('map_build_octomap', '/api/v1/maps/{name}/build_octomap', name), {
      method: 'POST',
      ...(options ? { headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(options) } : {}),
    })
    return await readMapLifecycle(res)
  } finally {
    invalidateCoalesced('mapList')
  }
}

export async function validateMapPlan(
  name: string,
  x: number,
  y: number,
  z = 0,
): Promise<Record<string, unknown>> {
  return postJson<Record<string, unknown>>(
    mapNamedPath('map_validate_plan', '/api/v1/maps/{name}/validate_plan', name),
    { x, y, z },
  )
}

// --- Session status ---

export type SessionState = SessionEvent['data']

function normalizeInspectionRoute(route: InspectionRoute): InspectionRoute {
  return {
    ...route,
    points: (route.points ?? []).map(point => {
      const raw = point as InspectionRoute['points'][number] & {
        position_tolerance_m?: number
        dwell_s?: number
      }
      return {
        ...point,
        tolerance: Number.isFinite(Number(raw.tolerance))
          ? Number(raw.tolerance)
          : Number(raw.position_tolerance_m ?? 0.35),
        dwell: Number.isFinite(Number(raw.dwell))
          ? Number(raw.dwell)
          : Number(raw.dwell_s ?? 0),
      }
    }),
  }
}

export async function resumeNavigation(): Promise<ControlCommandResponse> {
  const response = await postJson<ControlCommandResponse>(
    apiPath('navigation_resume', '/api/v1/navigation/resume'),
    commandBody('navigation_resume', {}),
  )
  if (!response.ok) throw new Error(response.status || '恢复请求被拒绝')
  for (let attempt = 0; attempt < 12; attempt += 1) {
    const status = await fetchNavigationStatus()
    if (status.control?.resume_required === false) {
      const authority = status.control?.authority
      const permission = status.motion?.permission
      if (authority === 'UNKNOWN' || permission === 'UNKNOWN') {
        if (attempt < 11) await new Promise(resolve => setTimeout(resolve, 150))
        continue
      }
      if (permission === 'ESTOPPED') {
        throw new Error('控制暂停未恢复：急停仍在生效')
      }
      // A task pause or input hold can remain after the control hold is released.
      // Motion permission is reported separately; this command never starts a task.
      return response
    }
    if (attempt < 11) await new Promise(resolve => setTimeout(resolve, 150))
  }
  throw new Error('恢复请求已接受，但控制状态仍未确认；请查看控制状态')
}

export async function fetchSession(): Promise<SessionState> {
  return fetchJson<SessionState>(apiPath('session', '/api/v1/session'))
}

export async function resetMapCloud(): Promise<MapLifecycleResponse> {
  invalidateCoalesced('bootstrap', 'mapList', 'mapOperations')
  try {
    const res = await dashboardFetch(apiPath('map_cloud_reset', '/api/v1/map_cloud/reset'), { method: 'POST' })
    const data = await readMapLifecycle(res)
    if (typeof window !== 'undefined') {
      window.dispatchEvent(new CustomEvent('lingtu:cloud-reset'))
    }
    return data
  } finally {
    invalidateCoalesced('bootstrap', 'mapList', 'mapOperations')
  }
}

export async function fetchMapEditCloud(name: string, contentEpoch: number, signal?: AbortSignal) {
  const preview = await fetchMapPreview(name, contentEpoch, signal, 'full')
  const cloud = await decodePcdBuffer(preview.buffer, signal)
  return { points: cloud.positions, frameId: preview.frameId, contentEpoch: preview.contentEpoch }
}

export async function fetchSavedMapPointCloud(
  name: string,
  options: FetchSavedMapPointCloudOptions = {},
): Promise<SavedMapPointCloud> {
  const lod = options.lod ?? 'preview'
  if (options.streamChunks && lod !== 'full') {
    const chunked = await fetchMapChunks(name, {
      focus: options.focus,
      radius: options.chunkRadius,
      maxPoints: options.maxPoints,
      signal: options.signal,
    })
    if (chunked) {
      return {
        points: chunked.cloud.positions,
        frameId: chunked.frameId,
        epoch: null,
        mapName: chunked.meta.name || name,
        contentEpoch: options.contentEpoch ?? null,
        timestamp: Date.now() / 1000,
        lod,
        colorRange: chunked.cloud.colorRange,
        bounds: chunked.cloud.bounds,
        chunked: true,
        chunkCenter: chunked.meta.center,
        chunkSizeM: chunked.meta.chunk_size_m,
      }
    }
  }
  const preview = await fetchMapPreview(name, options.contentEpoch, options.signal, lod)
  const frameId = preview.frameId.replace(/^\/+/, '')
  if (!frameId) throw new Error('Saved map response is missing frame_id')
  const cloud = await decodePcdBuffer(preview.buffer, options.signal)
  return {
    points: cloud.positions,
    frameId,
    epoch: null,
    mapName: preview.mapId,
    contentEpoch: preview.contentEpoch,
    timestamp: Date.now() / 1000,
    lod,
    colorRange: cloud.colorRange,
    bounds: cloud.bounds,
    chunked: false,
  }
}

export async function fetchSavedMapPoints(name: string): Promise<Float32Array> {
  return (await fetchSavedMapPointCloud(name)).points
}

const RELOCALIZE_TIMEOUT_MS = 45_000
const GLOBAL_RELOCALIZE_TIMEOUT_MS = 95_000

export async function relocalize(
  mapName: string,
  x: number,
  y: number,
  yaw: number,
  z: number = 0,
): Promise<LocalizationOperationResponse> {
  invalidateCoalesced('bootstrap')
  try {
    const res = await dashboardFetch(apiPath('localization_relocalize', '/api/v1/localization/relocalizations'), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        map_name: mapName,
        mode: 'seeded',
        initial_pose: { x, y, z, yaw },
      }),
      signal: AbortSignal.timeout(RELOCALIZE_TIMEOUT_MS),
    })
    return await readLocalizationOperation(res)
  } finally {
    invalidateCoalesced('bootstrap')
  }
}

export async function globalRelocalize(mapName: string): Promise<LocalizationOperationResponse> {
  invalidateCoalesced('bootstrap')
  try {
    const res = await dashboardFetch(apiPath('localization_relocalize', '/api/v1/localization/relocalizations'), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ map_name: mapName, mode: 'global' }),
      signal: AbortSignal.timeout(GLOBAL_RELOCALIZE_TIMEOUT_MS),
    })
    return await readLocalizationOperation(res)
  } finally {
    invalidateCoalesced('bootstrap')
  }
}

// --- Diagnostics / bag recording ---

export async function fetchRecordingStatus(): Promise<RecordingStatusResponse> {
  return fetchJson<RecordingStatusResponse>(apiPath('recording_status', '/api/v1/recordings/status'))
}

export async function fetchRecordingCatalog(): Promise<RecordingCatalogResponse> {
  return fetchJson<RecordingCatalogResponse>('/api/v1/recordings/catalog')
}

export async function fetchRecordingStreams(): Promise<RecordingStreamsResponse> {
  const raw = await fetchJson<RecordingStreamsResponse & {
    zenoh_live?: boolean
    streams?: Array<{ topic?: string; active?: boolean; age_ms?: number | null; rate_hz?: number; bytes_per_second?: number; message_count?: number }>
    ts?: number
  }>('/api/v1/recordings/streams')
  if (Array.isArray(raw.topics)) return raw
  // Normalize Rust gateway { available, zenoh_live, streams: [{ topic, active, age_ms }] } payload.
  const streams = Array.isArray(raw.streams) ? raw.streams : []
  const topics = streams
    .filter((item): item is typeof item & { topic: string } => typeof item?.topic === 'string' && item.topic.length > 0)
    .map(item => ({
      topic: item.topic,
      type_name: '',
      message_count: typeof item.message_count === 'number' ? item.message_count : (item.active ? 1 : 0),
      bytes_received: 0,
      rate_hz: typeof item.rate_hz === 'number' ? item.rate_hz : (item.active ? 1 : 0),
      bytes_per_second: typeof item.bytes_per_second === 'number' ? item.bytes_per_second : 0,
      last_sample_age_ms: typeof item.age_ms === 'number' && Number.isFinite(item.age_ms) ? item.age_ms : null,
      source_time_ns: null,
      preview: {},
    }))
  const available = Boolean(raw.available && raw.zenoh_live !== false)
  return {
    ok: raw.ok !== false,
    available,
    state: raw.state ?? (available ? 'observing' : 'unavailable'),
    snapshot_age_ms: typeof raw.snapshot_age_ms === 'number' ? raw.snapshot_age_ms : 0,
    topics,
  }
}

export async function fetchRecordingSeries(sessionId: string, query: RecordingSeriesQuery, signal?: AbortSignal): Promise<RecordingSeriesResponse> {
  const params = new URLSearchParams({ topic: query.topic })
  if (query.field) params.set('field', query.field)
  if (query.start !== undefined) params.set('start', String(query.start))
  if (query.end !== undefined) params.set('end', String(query.end))
  if (query.max_points !== undefined) params.set('max_points', String(query.max_points))
  return readJsonResponse<RecordingSeriesResponse>(await dashboardFetch(`/api/v1/recordings/${encodeURIComponent(sessionId)}/series?${params}`, { signal }))
}

export async function fetchRecordingSceneInfo(sessionId: string, signal?: AbortSignal): Promise<RecordingSceneInfoResponse> {
  return readJsonResponse<RecordingSceneInfoResponse>(await dashboardFetch(`/api/v1/recordings/${encodeURIComponent(sessionId)}/scene-info`, { signal }))
}

export async function fetchRecordingScene(sessionId: string, query: RecordingSceneQuery, signal?: AbortSignal): Promise<RecordingSceneResponse> {
  const params = new URLSearchParams({ start: String(query.start), end: String(query.end), max_frames: '32', max_points: '2048', max_poses: '2000' })
  if (query.cloud_topic) params.set('cloud_topic', query.cloud_topic)
  if (query.pose_topic) params.set('pose_topic', query.pose_topic)
  for (const topic of query.path_topic ?? []) params.append('path_topic', topic)
  return readJsonResponse<RecordingSceneResponse>(await dashboardFetch(`/api/v1/recordings/${encodeURIComponent(sessionId)}/scene?${params}`, { signal }))
}

export async function fetchRecordingCameraFrame(sessionId: string, segment: number, time: number, cameraId: string, signal?: AbortSignal): Promise<RecordingCameraFrame | null> {
  const params = new URLSearchParams({ segment: String(segment), t: String(time), camera_id: cameraId })
  const response = await dashboardFetch(`/api/v1/recordings/${encodeURIComponent(sessionId)}/camera-frame?${params}`, { signal })
  if (response.status === 204) return null
  if (!response.ok) { await readJsonResponse(response); return null }
  const timestamp = response.headers.get('X-Recording-Time-S')
  const frameTime = timestamp === null ? NaN : Number(timestamp)
  if (!Number.isFinite(frameTime)) throw new Error('recording_camera_frame_time_missing')
  const mediaTime = response.headers.get('X-Recording-Media-Time-S')
  const frameIndex = response.headers.get('X-Recording-Frame-Index')
  return { blob: await response.blob(), t: frameTime, mediaTime: mediaTime === null ? null : Number(mediaTime), timing: response.headers.get('X-Recording-Timing') ?? 'segment_cfr_estimate', sourceTimeNs: response.headers.get('X-Recording-Source-Time-Ns'), frameIndex: frameIndex === null ? null : Number(frameIndex), frameId: response.headers.get('X-Recording-Frame-Id') }
}

export async function fetchRecordingList(limit = 100): Promise<RecordingListResponse> {
  const bounded = Math.max(1, Math.min(256, Math.trunc(limit)))
  return fetchJson<RecordingListResponse>(`/api/v1/recordings?limit=${bounded}`)
}

export async function fetchRecordingDetail(sessionId: string): Promise<RecordingDetailResponse> {
  return fetchJson<RecordingDetailResponse>(
    `/api/v1/recordings/${encodeURIComponent(sessionId)}`,
  )
}

export async function fetchRecordingSummary(sessionId: string): Promise<RecordingSummaryResponse> {
  return fetchJson<RecordingSummaryResponse>(`/api/v1/recordings/${encodeURIComponent(sessionId)}/summary`)
}

export async function validateRecording(sessionId: string): Promise<RecordingValidationResponse> {
  return postJson<RecordingValidationResponse>(`/api/v1/recordings/${encodeURIComponent(sessionId)}/validate`)
}

export async function fetchRecordingEvents(sessionId: string, signal?: AbortSignal): Promise<RecordingEventsResponse> {
  return readJsonResponse<RecordingEventsResponse>(await dashboardFetch(`/api/v1/recordings/${encodeURIComponent(sessionId)}/events`, { signal }))
}

export async function fetchBlackboxStatus(): Promise<BlackboxStatusResponse> {
  return fetchJson<BlackboxStatusResponse>('/api/v1/recordings/blackbox')
}

export async function startBlackbox(): Promise<BlackboxStatusResponse> {
  return postJson<BlackboxStatusResponse>('/api/v1/recordings/blackbox/start')
}

export async function saveBlackbox(window: { before_s?: number; after_s?: number; note?: string } = {}): Promise<{ ok: boolean; t_ns: number; kind: string }> {
  return postJson('/api/v1/recordings/blackbox/save', window)
}

export function recordingArtifactUrl(sessionId: string, artifactPath: string): string {
  const encodedPath = artifactPath.split('/').map(part => encodeURIComponent(part)).join('/')
  return `/api/v1/recordings/${encodeURIComponent(sessionId)}/files/${encodedPath}`
}

export function recordingArchiveUrl(sessionId: string): string {
  return `/api/v1/recordings/${encodeURIComponent(sessionId)}/archive`
}

export async function deleteRecording(sessionId: string): Promise<{ ok: boolean; session_id: string }> {
  return readJsonResponse<{ ok: boolean; session_id: string }>(await dashboardFetch(
    `/api/v1/recordings/${encodeURIComponent(sessionId)}`,
    { method: 'DELETE' },
  ))
}

export async function startRecording(
  config: RecordingStartConfig = {},
): Promise<RecordingOperationResponse> {
  return postJson<RecordingOperationResponse>(
    apiPath('recording_start', '/api/v1/recordings/start'),
    {
      duration: config.duration ?? 600,
      prefix: config.prefix ?? 'web',
      capture_profile: config.capture_profile ?? 'sensors',
      ...(config.task_id !== undefined ? { task_id: config.task_id } : {}),
      camera: config.camera ?? false,
      minimum_free_gib: config.minimum_free_gib ?? 5,
      ...(config.topics !== undefined ? { topics: config.topics } : {}),
    },
  )
}

export async function stopRecording(): Promise<RecordingOperationResponse> {
  return postJson<RecordingOperationResponse>(apiPath('recording_stop', '/api/v1/recordings/stop'))
}

export type RuntimeLogLevel = 'info' | 'ok' | 'warn' | 'error'
export type RuntimeLogCategory = 'nav' | 'mode' | 'task' | 'safety' | 'asset' | 'system'

export interface RuntimeLogEntry {
  id: string
  ts: number
  level: RuntimeLogLevel
  category: RuntimeLogCategory
  message: string
  detail?: string
  source?: string
}

export interface RuntimeLogListResponse {
  ok: boolean
  count: number
  entries: RuntimeLogEntry[]
  ts: number
}

export async function fetchRuntimeLogs(options: {
  level?: RuntimeLogLevel
  category?: RuntimeLogCategory
  limit?: number
} = {}): Promise<RuntimeLogListResponse> {
  const params = new URLSearchParams()
  if (options.level) params.set('level', options.level)
  if (options.category) params.set('category', options.category)
  if (options.limit !== undefined) params.set('limit', String(Math.max(1, Math.min(500, Math.trunc(options.limit)))))
  const qs = params.toString()
  return fetchJson<RuntimeLogListResponse>(qs ? `/api/v1/logs?${qs}` : '/api/v1/logs')
}

export async function clearRuntimeLogs(): Promise<{ ok: boolean; ts: number }> {
  return readJsonResponse<{ ok: boolean; ts: number }>(await dashboardFetch('/api/v1/logs', { method: 'DELETE' }))
}

export function runtimeLogsExportUrl(): string {
  return '/api/v1/logs/export'
}

export interface GeographicRouteStep {
  instruction: string
  road_name: string
  distance_m: number
  duration_s: number
  walk_type: string
}

export interface GeographicRouteResponse {
  ok: boolean
  distance_m?: number
  duration_s?: number
  origin_gcj02?: [number, number]
  destination_gcj02?: [number, number]
  polyline_gcj02?: [number, number][]
  steps?: GeographicRouteStep[]
  error?: string
}

export async function planGeographicRoute(params: {
  origin?: { longitude: number; latitude: number; datum: string }
  destination: { longitude: number; latitude: number; datum: string }
}): Promise<GeographicRouteResponse> {
  return postJson<GeographicRouteResponse>('/api/v1/geography/route', params)
}

export interface AMapConfigState {
  state: string
  key: string | null
  has_key?: boolean
  has_security_code?: boolean
  has_web_key?: boolean
  service_host: string
}

export async function saveAMapConfig(params: {
  key?: string | null
  security_code?: string | null
  web_key?: string | null
}): Promise<AMapConfigState> {
  return readJsonResponse<AMapConfigState>(
    await dashboardFetch('/api/v1/geography/map-config', {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(params),
    }),
  )
}

export async function verifyAMapWebKey(webKey?: string): Promise<{ ok: boolean; error?: string }> {
  return postJson<{ ok: boolean; error?: string }>(
    '/api/v1/geography/verify',
    webKey ? { web_key: webKey } : {},
  )
}

export interface GeographicPoiItem {
  poi_id: string
  name: string
  address: string
  cityname: string
  adname: string
  longitude: number
  latitude: number
  datum: string
}

export interface GeographicPoiSearchResponse {
  ok: boolean
  source?: string
  pois: GeographicPoiItem[]
  error?: string
}

export async function searchGeographicPois(params: {
  keywords: string
  city?: string
  location?: { longitude: number; latitude: number }
  bounds_gcj02?: [number, number, number, number]
  limit?: number
}): Promise<GeographicPoiSearchResponse> {
  return postJson<GeographicPoiSearchResponse>('/api/v1/geography/poi-search', params)
}

export interface OpenXNavStatusResponse {
  running: boolean
  run_id: string | null
  last_event: Record<string, unknown> | null
}

export async function startOpenXNav(params: {
  instruction?: string
  destination?: { name?: string; longitude: number; latitude: number; datum: string }
  polyline_gcj02?: [number, number][]
}): Promise<Record<string, unknown>> {
  return postJson<Record<string, unknown>>('/api/v1/openxnav/start', params)
}

export async function stopOpenXNav(): Promise<Record<string, unknown>> {
  return postJson<Record<string, unknown>>('/api/v1/openxnav/stop')
}

export async function fetchOpenXNavStatus(): Promise<OpenXNavStatusResponse> {
  return fetchJson<OpenXNavStatusResponse>('/api/v1/openxnav/status')
}
