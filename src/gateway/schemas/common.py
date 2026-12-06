"""Shared Gateway schema base models, receipts, errors, and links."""

from __future__ import annotations

import time
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, field_validator, model_validator

from runtime.tf.frames import body_frame_id, map_frame_id

GATEWAY_MAP_FRAME_ID = map_frame_id()
GATEWAY_BODY_FRAME_ID = body_frame_id()
MapFrameId = Literal["map"]

class GatewayResponseModel(BaseModel):
    """Base model that documents known fields without stripping future additions."""

    model_config = ConfigDict(extra="allow")


class CommandReceipt(GatewayResponseModel):
    name: str
    task_id: str | None = None
    request_id: str | None = None
    native_request_id: str | None = None
    client_id: str
    accepted: bool
    replay: bool
    ts: float


class GatewayCommandErrorDetail(GatewayResponseModel):
    reason_code: str
    reason: str | None = None
    source: str | None = None
    path: str | None = None
    blockers: list[str] = Field(default_factory=list)
    advisories: list[str] = Field(default_factory=list)
    safety: dict[str, Any] | None = None
    preview: dict[str, Any] | None = None
    lease: dict[str, Any] | None = None
    state: str | None = None
    has_odometry: bool | None = None
    session_mode: str | None = None
    localization: dict[str, Any] | None = None
    native_ack: dict[str, Any] | None = None
    task_id: str | None = None
    request_id: str | None = None
    error: str | None = None


class GatewayErrorResponse(GatewayResponseModel):
    schema_version: int = 1
    ok: Literal[False] = False
    error: str
    message: str | None = None
    detail: dict[str, Any] | GatewayCommandErrorDetail | None = None
    command: CommandReceipt | None = None


class ServerInfo(GatewayResponseModel):
    api_version: str
    time: float


class EndpointSpec(GatewayResponseModel):
    method: str
    path: str
    operation_id: str | None = None
    request_schema: str | None = None
    response_schema: str | None = None
    response_content_types: list[str] = Field(default_factory=list)
    status_codes: list[str] = Field(default_factory=list)


class SSEEventEnvelope(GatewayResponseModel):
    schema_version: int = 1
    event_id: int | None = None
    reliable_seq: int | None = None
    type: str
    ts: float
    data: Any = None


class TeleopSummary(GatewayResponseModel):
    active: bool
    clients: int


class LivenessResponse(GatewayResponseModel):
    status: str
    ts: float
    details_url: str = "/api/v1/health?details=true"
    gateway: dict[str, Any] = Field(default_factory=dict)
    sensors: dict[str, Any] = Field(default_factory=dict)


class HealthResponse(GatewayResponseModel):
    status: str
    modules_ok: int = 0
    modules_fail: int = 0
    gateway: dict[str, Any] = Field(default_factory=dict)
    teleop: TeleopSummary
    sensors: dict[str, Any] = Field(default_factory=dict)
    slam_hz: float = 0.0
    map_points: int = 0
    has_odom: bool = False
    modules: dict[str, str] = Field(default_factory=dict)
    brainstem: dict[str, Any] = Field(default_factory=dict)
    issues: list[dict[str, Any]] = Field(default_factory=list)
    advisories: list[dict[str, Any]] = Field(default_factory=list)


class ClientLinks(GatewayResponseModel):
    robot_capabilities: str | None = None
    robot_sensor: str | None = None
    bootstrap: str | None = None
    capabilities: str | None = None
    traffic: str | None = None
    state: str | None = None
    scene_graph: str | None = None
    locations: str | None = None
    location_detail: str | None = None
    path: str | None = None
    localization_status: str | None = None
    navigation_status: str | None = None
    navigation_goal_status: str | None = None
    navigation_task_status: str | None = None
    runtime_dataflow: str | None = None
    runtime_dataflow_topic: str | None = None
    runtime_dataflow_subscribe: str | None = None
    readiness: str | None = None
    metrics: str | None = None
    events: str | None = None
    events_ws: str | None = None
    teleop_ws: str | None = None
    camera_ws: str | None = None
    cloud_ws: str | None = None
    scan_ws: str | None = None
    camera_snapshot: str | None = None
    webrtc_whep: str | None = None
    webrtc_status: str | None = None
    health: str | None = None
    session: str | None = None
    navigation_goal_candidate: str | None = None
    navigation_plan: str | None = None
    inspection_acceptance: str | None = None
    inspection_routes: str | None = None
    inspection_route_detail: str | None = None
    inspection_tasks: str | None = None
    inspection_task_status: str | None = None
    inspection_task_report: str | None = None
    inspection_task_pause: str | None = None
    inspection_task_resume: str | None = None
    inspection_task_cancel: str | None = None
    inspection_status: str | None = None
    inspection_schedules: str | None = None
    inspection_schedule_detail: str | None = None
    navigation_cancel: str | None = None
    navigation_task_cancel: str | None = None
    navigation_task_pause: str | None = None
    navigation_task_resume: str | None = None
    navigation_resume: str | None = None
    goal: str | None = None
    navigate_click: str | None = None
    stop: str | None = None
    estop_reset: str | None = None
    instruction: str | None = None
    visual_servo: str | None = None
    follow_stop_active: str | None = None
    mode: str | None = None
    lease: str | None = None
    maps: str | None = None
    map_delete: str | None = None
    map_build_occupancy: str | None = None
    map_rename: str | None = None
    map_save: str | None = None
    map_operations: str | None = None
    map_operation_status: str | None = None
    map_operation_cancel: str | None = None
    map_operation_retry: str | None = None
    map_operation_process: str | None = None
    map_operation_reoptimize: str | None = None
    map_operation_source: str | None = None
    map_import_pcd: str | None = None
    map_crop: str | None = None
    map_edit_preview: str | None = None
    map_no_go: str | None = None
    map_surface: str | None = None
    map_no_go_region: str | None = None
    map_mark_zone: str | None = None
    map_build_octomap: str | None = None
    map_validate_plan: str | None = None
    map_cloud_reset: str | None = None
    map_points: str | None = None
    saved_map_points: str | None = None
    map_minimap: str | None = None
    explore_status: str | None = None
    explore_start: str | None = None
    explore_stop: str | None = None
    explore_directed: str | None = None
    explore_directed_clear: str | None = None
    service_status: str | None = None
    slam_status: str | None = None
    localization_relocalize: str | None = None
    localization_map_tracking: str | None = None
    recording_start: str | None = None
    recording_stop: str | None = None
    recording_status: str | None = None
    memory_temporal: str | None = None
    memory_temporal_semantic: str | None = None
    diagnostic_pack: str | None = None
    field_check: str | None = None
    routecheck_latest: str | None = None
    real_runtime_evidence_latest: str | None = None
    runtime_contract: str | None = None
