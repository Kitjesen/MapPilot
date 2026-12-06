"""Recording, camera/WebRTC media, traffic, bootstrap, and capability Gateway schemas."""

from __future__ import annotations

import time
from typing import Any, Literal

from pydantic import BaseModel, Field, FiniteFloat, field_validator, model_validator

from .common import (
    ClientLinks,
    EndpointSpec,
    GATEWAY_MAP_FRAME_ID,
    GatewayResponseModel,
    ServerInfo,
    TeleopSummary,
)
from .navigation import LocalizationStatusResponse, NavigationStatusResponse

class RecordingStopRequest(BaseModel):
    expected_session_id: str | None = None


class RecordingStartRequest(BaseModel):
    duration: int = Field(default=600, ge=1, le=86400)
    prefix: str = Field(
        default="web",
        min_length=1,
        max_length=40,
        pattern=r"^[A-Za-z0-9_-]+$",
    )
    # The native catalog owns valid topic names and transport configuration.
    capture_profile: Literal["sensors", "evidence"] = "sensors"
    topics: list[str] | None = None
    task_id: str | None = None
    camera: bool = False
    minimum_free_gib: int = Field(default=5, ge=1, le=100)

    @model_validator(mode="after")
    def bind_evidence_to_inspection_task(self) -> RecordingStartRequest:
        if self.topics == [] and (not self.camera or self.capture_profile == "evidence"):
            raise ValueError("select a DDS topic, or enable camera-only sensor recording")
        if self.task_id is not None:
            self.task_id = self.task_id.strip()
            if not self.task_id:
                raise ValueError("task_id must not be blank")
            if "\x00" in self.task_id or len(self.task_id.encode("utf-8")) > 256:
                raise ValueError("task_id must be at most 256 UTF-8 bytes and contain no NUL")
        if self.capture_profile == "evidence" and self.task_id is None:
            raise ValueError("task_id is required for evidence recording")
        if self.capture_profile == "sensors" and self.task_id is not None:
            raise ValueError("task_id is only valid for evidence recording")
        return self


class RecordingOperationResponse(GatewayResponseModel):
    status: str | None = None
    state: str | None = None
    backend: str | None = None
    session_id: str | None = None
    path: str | None = None
    pid: int | None = None
    duration: int | None = None
    prefix: str | None = None
    capture_profile: Literal["sensors", "evidence"] | None = None
    topics: list[str] | None = None
    task_id: str | None = None
    camera: bool | None = None
    minimum_free_gib: int | None = None
    error: str | None = None
    detail: Any = None


class RecordingStatusResponse(GatewayResponseModel):
    available: bool = False
    healthy: bool = False
    backend: str = "native_mcap"
    state: str = "idle"
    session_id: str | None = None
    recording: bool
    path: str | None = None
    duration_s: float = 0.0
    size_bytes: int = 0
    size_truncated: bool = False
    pid: int | None = None
    exit_code: int | None = None
    disk_free: int = 0
    disk_total: int = 0
    error: str | None = None


class WebRTCStatusResponse(GatewayResponseModel):
    available: bool
    reason: str | None = None
    status: int | None = None
    streams: list[str] = Field(default_factory=list)
    backend: Literal["native"]
    ice_servers: list[dict[str, Any]] = Field(default_factory=list)
    rotation_degrees: int = 0
    whep_available: bool | None = None
    source_ready: bool | None = None
    source_status: dict[str, Any] | None = None


class CameraPortStatus(GatewayResponseModel):
    frames: int = 0
    fps: float = 0.0
    stale_ms: float | None = None


class CameraInfoStatus(GatewayResponseModel):
    frames: int = 0
    active_topic: str | None = None
    preferred_topic: str | None = None
    topics: list[str] = Field(default_factory=list)


class CameraJpegStatus(GatewayResponseModel):
    cached: bool = False
    seq: int = 0
    bytes: int = 0


class CameraMediaStatus(GatewayResponseModel):
    schema_version: int
    available: bool
    status: Literal["streaming", "idle", "stale", "error", "not_loaded"]
    reason: str | None = None
    backend: str | None = None
    fps: float = 0.0
    frames: int = 0
    color: CameraPortStatus
    depth: CameraPortStatus
    camera_info: CameraInfoStatus
    reconnect_count: int = 0
    service_recovery_allowed: bool = False
    service_recovery_suppressed: bool = False
    jpeg: CameraJpegStatus
    ts: float
    error: str | None = None


class WHEPMediaStatus(GatewayResponseModel):
    supported: bool
    endpoint: str
    status: str = "/api/v1/webrtc/status"


class AppMediaLinks(GatewayResponseModel):
    events: str
    events_ws: str | None = None
    teleop_ws: str
    camera_ws: str
    cloud_ws: str
    scan_ws: str | None = None
    camera_snapshot: str
    webrtc_whep: str | None = None
    webrtc_status: str | None = None
    camera: CameraMediaStatus
    whep: WHEPMediaStatus


class RealtimeEventsCapability(GatewayResponseModel):
    path: str
    transport: Literal["sse"]
    initial_snapshot: bool
    heartbeat_s: float
    schema_version: int | None = None
    event_schema: str | None = None
    event_id_field: str | None = None
    timestamp_field: str | None = None
    heartbeat_type: str | None = None
    snapshot_type: str | None = None
    event_types: list[str] = Field(default_factory=list)
    diagnostic_event_types: list[str] = Field(default_factory=list)
    named_events: bool | None = None
    browser_handler: str | None = None
    retry_ms: int | None = None
    replay_supported: bool | None = None
    last_event_id_header: str | None = None
    drop_policy: str | None = None
    large_event_policy: dict[str, Any] = Field(default_factory=dict)


class RealtimeTeleopCapability(GatewayResponseModel):
    path: str
    transport: Literal["websocket"]
    control_messages: list[str] = Field(default_factory=list)
    binary_camera_frames: bool


class RealtimeCameraCapability(GatewayResponseModel):
    path: str
    transport: Literal["websocket"]
    binary_camera_frames: bool
    explicit_subscription: bool


class RealtimeCloudCapability(GatewayResponseModel):
    path: str
    transport: Literal["websocket"]
    binary_point_cloud_frames: bool
    semantic: str | None = None
    drop_policy: str | None = None


class AppRealtimeCapabilities(GatewayResponseModel):
    events: RealtimeEventsCapability
    events_ws: dict[str, Any] | None = None
    teleop: RealtimeTeleopCapability
    camera: RealtimeCameraCapability
    cloud: RealtimeCloudCapability
    scan: RealtimeCloudCapability | None = None
    scene_layers: dict[str, Any] = Field(default_factory=dict)


class ValidationGateCapability(GatewayResponseModel):
    schema_version: str
    scope: str
    acceptance_step: int | None = None
    required_when: str | None = None
    command: str | None = None
    artifact: str
    expected_runtime_contract: str | None = None


class TrafficSSEStats(GatewayResponseModel):
    clients: int = 0
    queue_maxsize: int | None = None
    queue_depths: list[int] = Field(default_factory=list)
    max_depth_seen: int = 0
    latest_event_id: int = 0
    published_events: int = 0
    dropped_events: int = 0
    suppressed_events: dict[str, int] = Field(default_factory=dict)
    raster_min_interval_s: float | None = None
    drop_policy: str | None = None


class TrafficCloudStats(GatewayResponseModel):
    clients: int = 0
    queue_maxsize: int | None = None
    queue_depths: list[int] = Field(default_factory=list)
    max_depth_seen: int = 0
    published_frames: int = 0
    dropped_frames: int = 0
    drop_policy: str | None = None
    latest_seq: int = 0


class AppTrafficResponse(GatewayResponseModel):
    schema_version: int
    ts: float
    server: ServerInfo
    status: Literal["ok", "degraded"]
    sse: TrafficSSEStats
    cloud: TrafficCloudStats
    scan: TrafficCloudStats | None = None
    recommended_client_rates_hz: dict[str, float] = Field(default_factory=dict)
    client_policy: dict[str, Any]
    warnings: list[str] = Field(default_factory=list)
    links: ClientLinks


class StateResponse(GatewayResponseModel):
    schema_version: Literal[4] = 4
    ts: float
    server: ServerInfo
    lease: dict[str, Any]
    teleop: TeleopSummary
    mode: dict[str, Any] | None = None
    session: dict[str, Any]
    safety: dict[str, Any]
    localization: LocalizationStatusResponse
    navigation: NavigationStatusResponse
    visual_servo: dict[str, Any] | None = None
    robot_status: dict[str, Any] | None = None
    map: dict[str, Any]
    scene: dict[str, Any]
    path: dict[str, Any]
    media: AppMediaLinks
    links: ClientLinks


class AppBootstrapResponse(GatewayResponseModel):
    schema_version: Literal[4] = 4
    ts: float
    server: ServerInfo
    robot: dict[str, Any]
    session: dict[str, Any]
    safety: dict[str, Any]
    localization: LocalizationStatusResponse
    navigation: NavigationStatusResponse
    control: dict[str, Any]
    map: dict[str, Any]
    scene: dict[str, Any]
    path: dict[str, Any]
    media: AppMediaLinks
    traffic: dict[str, Any]
    capabilities: dict[str, bool]
    runtime_products: dict[str, Any] = Field(default_factory=dict)
    capabilities_endpoint: str
    links: ClientLinks


class AppCapabilitiesResponse(GatewayResponseModel):
    schema_version: int
    ts: float
    server: ServerInfo
    features: dict[str, bool]
    runtime_products: dict[str, Any] = Field(default_factory=dict)
    endpoints: dict[str, dict[str, EndpointSpec]]
    probes: dict[str, EndpointSpec]
    validation_gates: dict[str, ValidationGateCapability]
    realtime: AppRealtimeCapabilities
    client_policy: dict[str, Any]
    links: ClientLinks
