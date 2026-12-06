"""Inspection route, task, guidance, evidence, and acceptance Gateway schemas."""

from __future__ import annotations

import time
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, field_validator, model_validator

from .common import GATEWAY_MAP_FRAME_ID, GatewayResponseModel

InspectionFailurePolicy = Literal["stop", "retry", "skip"]
_UINT64_MAX = (1 << 64) - 1

class InspectionPointSettings(BaseModel):
    model_config = ConfigDict(extra="forbid")
    dwell: float = Field(default=3, ge=0, le=3600, allow_inf_nan=False)
    action: str = "capture:overview"

    @field_validator("action")
    @classmethod
    def supported_action(cls, value: str) -> str:
        from runtime.contracts.inspection_evidence import SUPPORTED_ACTIONS

        if value and value not in SUPPORTED_ACTIONS:
            raise ValueError("unsupported inspection point action")
        return value


class InspectionAcceptanceRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    mode: Literal["non_motion", "simulation", "field"] = "simulation"
    points: list[str] = Field(default_factory=list)
    tag: str | None = Field(default=None, max_length=128)
    require_octomap: bool = False
    require_occupancy: bool = False
    expected_data_source: str | None = None
    expected_source_profile: str | None = None
    expected_frame_id: str | None = None


class ProductFieldCheckRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    mode: Literal["non_motion", "simulation", "field"] = "simulation"
    require_octomap: bool = False
    require_occupancy: bool = False
    expected_data_source: str | None = None
    expected_source_profile: str | None = None
    expected_frame_id: str | None = None


class ProductFieldCheckResponse(GatewayResponseModel):
    schema_version: str
    ok: bool
    mode: str
    summary: str
    map: dict[str, Any] = Field(default_factory=dict)
    runtime: dict[str, Any] = Field(default_factory=dict)
    navigation: dict[str, Any] = Field(default_factory=dict)
    evidence: dict[str, Any] = Field(default_factory=dict)
    blockers: list[str] = Field(default_factory=list)
    advisories: list[str] = Field(default_factory=list)


class InspectionAcceptanceTargetResult(GatewayResponseModel):
    name: str
    status: str
    ok: bool
    target_type: str | None = None
    source: str | None = None
    location_name: str | None = None
    preview_feasible: bool = False
    preview_count: int | None = None
    planner: str | None = None
    distance_m: float | None = None
    reasons: list[str] = Field(default_factory=list)
    error: str | None = None


class InspectionAcceptanceResponse(GatewayResponseModel):
    schema_version: str
    ok: bool
    summary: str
    mode: str = "field"
    field_ready: bool = False
    field_summary: str = "UNKNOWN"
    target_count: int = 0
    pass_count: int = 0
    fail_count: int = 0
    locations_count: int | None = None
    targets: list[InspectionAcceptanceTargetResult] = Field(default_factory=list)
    blockers: list[str] = Field(default_factory=list)
    advisories: list[str] = Field(default_factory=list)
    evidence: dict[str, Any] = Field(default_factory=dict)
    ts: float


class InspectionRoutePointRequest(BaseModel):
    id: str = Field(min_length=1, max_length=128)
    x: float
    y: float
    z: float = 0.0
    yaw: float | None = None
    tolerance: float = Field(default=0.35, gt=0.0, le=5.0)
    dwell: float = Field(default=0.0, ge=0.0, le=3600.0)
    # MVP inspection path: arrive, capture one synchronized overview, persist it.
    action: str = Field(default="capture:overview", max_length=128)
    enabled: bool = True


class InspectionRouteRequest(BaseModel):
    id: str = Field(min_length=1, max_length=128)
    name: str | None = Field(default=None, max_length=128)
    map_id: str = Field(min_length=1, max_length=128)
    map_content_epoch: int | None = Field(default=None, ge=0, strict=True)
    revision: int = Field(ge=1, le=_UINT64_MAX)
    points: list[InspectionRoutePointRequest] = Field(min_length=1)
    loop_count: int = Field(default=1, ge=1)
    loop_interval_s: float = Field(default=0.0, ge=0.0, allow_inf_nan=False)
    failure_policy: InspectionFailurePolicy = "stop"
    max_retries: int = Field(default=0, ge=0)


class InspectionTaskStartRequest(BaseModel):
    route_id: str = Field(min_length=1, max_length=128)
    map_id: str | None = Field(default=None, max_length=128)
    revision: int = Field(default=0, ge=0, le=_UINT64_MAX)
    request_id: str | None = Field(default=None, max_length=128)
    expected_product_session_id: str | None = Field(
        default=None, min_length=1, max_length=128
    )
    expected_env: Literal["real", "sim"] | None = None


class InspectionEvidenceReviewRequest(BaseModel):
    """A human finding for captured evidence; independent of motion status."""

    verdict: Literal["normal", "anomaly", "inconclusive"]
    note: str = Field(default="", max_length=2000)


class InspectionTaskControlRequest(BaseModel):
    reason: str = Field(default="operator", max_length=128)
    request_id: str | None = Field(default=None, max_length=128)
    expected_product_session_id: str | None = Field(
        default=None, min_length=1, max_length=128
    )
    expected_env: Literal["real", "sim"] | None = None


class InspectionRouteRecord(GatewayResponseModel):
    id: str
    name: str | None = None
    map_id: str | None = None
    map_content_epoch: int | None = Field(default=None, ge=0, strict=True)
    revision: int | None = None
    points: list[dict[str, Any]] = Field(default_factory=list)
    loop_count: int | None = None
    loop_interval_s: float = Field(default=0.0, ge=0.0, allow_inf_nan=False)
    failure_policy: str | None = None
    max_retries: int | None = None


class InspectionRouteResponse(GatewayResponseModel):
    schema_version: Literal["lingtu.inspection.v1"] = "lingtu.inspection.v1"
    ok: bool = True
    route: InspectionRouteRecord
    ts: float = Field(default_factory=time.time)


class InspectionRouteListResponse(GatewayResponseModel):
    schema_version: Literal["lingtu.inspection.v1"] = "lingtu.inspection.v1"
    ok: bool = True
    map_id: str
    routes: list[InspectionRouteRecord] = Field(default_factory=list)
    count: int
    ts: float = Field(default_factory=time.time)


class InspectionCommandResponse(GatewayResponseModel):
    schema_version: Literal["lingtu.inspection.v1"] = "lingtu.inspection.v1"
    ok: bool = True
    accepted: bool = True
    action: Literal["delete"]
    route_id: str | None = None
    map_id: str | None = None
    ts: float = Field(default_factory=time.time)


class InspectionTaskCommandResponse(GatewayResponseModel):
    schema_version: Literal["lingtu.inspection.task.v1"] = "lingtu.inspection.task.v1"
    ok: bool = True
    accepted: bool = True
    action: Literal["start", "pause", "resume", "cancel"]
    task_id: str
    request_id: str
    route_id: str | None = None
    map_id: str | None = None
    revision: int | None = None
    lifecycle: Literal["submission_accepted"] = "submission_accepted"
    terminal: bool = False
    ts: float = Field(default_factory=time.time)


class InspectionTaskStatusResponse(GatewayResponseModel):
    """Read-only projection of one native inspection task timeline."""

    schema_version: Literal["lingtu.inspection.task.v1"] = "lingtu.inspection.task.v1"
    found: bool
    task_id: str
    product_session_id: str | None = None
    current_state: Literal[
        "PLANNING",
        "EXECUTING",
        "PAUSED",
        "RECOVERING",
        "SUCCESS",
        "FAILED",
        "CANCELLED",
    ] | None
    state_available: bool
    phase: Literal[
        "VALIDATING",
        "PLANNING",
        "NAVIGATING",
        "DWELLING",
        "PAUSED",
        "RECOVERING",
        "SUCCEEDED",
        "FAILED",
        "CANCELLED",
        "SETTLING",
        "ACTION_PENDING",
        "PAUSING",
        "CANCELLING",
        "WAITING_NEXT_LOOP",
    ] | None = None
    transition: Literal["PAUSE_REQUESTED", "CANCEL_REQUESTED"] | None = None
    state_source: str
    execution_confirmed: bool
    terminal: bool
    terminal_source: str = ""
    reason: str = ""
    progress: dict[str, Any] = Field(default_factory=dict)
    available_actions: list[str] = Field(default_factory=list)
    can_pause: bool = False
    can_resume: bool = False
    can_cancel: bool = False
    identity: dict[str, Any] = Field(default_factory=dict)
    route_snapshot: dict[str, Any] | None = None
    last_submission: dict[str, Any] | None = None
    latest_event: dict[str, Any] | None = None
    timeline: list[dict[str, Any]] = Field(default_factory=list)
    recording: dict[str, Any] | None = None
    delivery: dict[str, Any] = Field(default_factory=dict)
    updated_at: float


class InspectionGuidanceIdentity(GatewayResponseModel):
    task_id: str
    route_id: str
    route_revision: int | None = None
    map_id: str
    map_content_epoch: int | None = None


class InspectionGuidanceGoal(GatewayResponseModel):
    frame_id: Literal["map"] = "map"
    x: float
    y: float
    z: float


class InspectionGuidanceRobotPose(InspectionGuidanceGoal):
    yaw: float


class InspectionGuidancePath(GatewayResponseModel):
    available: Literal[False] = False
    reason: Literal["execution_path_unbound"] = "execution_path_unbound"
    points: list[dict[str, Any]] = Field(default_factory=list)


class InspectionGuidanceRuntime(GatewayResponseModel):
    env: Literal["real", "sim"]
    product: str | None = None
    product_session_id: str | None = None
    state: Literal["active", "standby"]


class InspectionGuidanceResponse(GatewayResponseModel):
    schema_version: Literal["lingtu.inspection.guidance.v1"] = (
        "lingtu.inspection.guidance.v1"
    )
    task_id: str
    product_session_id: str | None = None
    identity: InspectionGuidanceIdentity
    available: bool
    reason: str
    point_id: str
    phase: str
    goal: InspectionGuidanceGoal | None = None
    robot_pose: InspectionGuidanceRobotPose | None = None
    path: InspectionGuidancePath = Field(default_factory=InspectionGuidancePath)
    runtime: InspectionGuidanceRuntime


class InspectionTaskListResponse(GatewayResponseModel):
    """Bounded discovery response for Gateway's non-authoritative task projection."""

    schema_version: Literal["lingtu.inspection.task.v1"] = "lingtu.inspection.task.v1"
    retention: Literal[
        "process_local_gateway_projection",
        "durable_gateway_projection",
    ]
    count: int = Field(ge=0)
    tasks: list[InspectionTaskStatusResponse] = Field(default_factory=list)
    ts: float


class InspectionTaskReportPoint(GatewayResponseModel):
    """One route visit and its business-evidence outcome."""

    loop_index: int = Field(ge=0)
    point_index: int = Field(ge=0)
    point_id: str
    action: str = ""
    status: Literal[
        "PENDING",
        "IN_PROGRESS",
        "COMPLETED",
        "SKIPPED",
        "FAILED",
        "CANCELLED",
        "NOT_VISITED",
        "MISSING_EVIDENCE",
        "INVALID_EVIDENCE",
        "UNAVAILABLE_EVIDENCE",
        "UNKNOWN",
    ]
    evidence_status: Literal[
        "NOT_REQUIRED",
        "PENDING",
        "VERIFIED",
        "MISSING",
        "INVALID",
        "UNAVAILABLE",
        "UNKNOWN",
    ]
    evidence_id: str = ""
    reason: str = ""

    inspection_result: Literal[
        "NOT_REQUIRED", "NOT_INSPECTED", "NEEDS_REVIEW", "NORMAL", "ANOMALY", "INCONCLUSIVE"
    ] = "NOT_INSPECTED"


class InspectionTaskReportResponse(GatewayResponseModel):
    """Read-only product outcome for one task-addressed inspection."""

    schema_version: Literal["lingtu.inspection.report.v1"]
    task_id: str
    report_status: Literal[
        "IN_PROGRESS",
        "COMPLETE",
        "PARTIAL",
        "FAILED",
        "CANCELLED",
        "UNKNOWN",
    ]
    acceptance: Literal[
        "PENDING",
        "ACCEPTABLE",
        "REVIEW_REQUIRED",
        "NOT_ACCEPTABLE",
        "UNKNOWN",
    ]
    terminal: bool
    execution: dict[str, Any]
    identity: dict[str, Any]
    coverage: dict[str, int]
    inspection_result: dict[str, Any] = Field(default_factory=dict)
    points: list[InspectionTaskReportPoint] = Field(default_factory=list)
    issues: list[dict[str, Any]] = Field(default_factory=list)


class InspectionStatusResponse(GatewayResponseModel):
    schema_version: Literal["lingtu.inspection.v1"] = "lingtu.inspection.v1"
    ok: bool = True
    status: dict[str, Any] = Field(default_factory=dict)
    ts: float = Field(default_factory=time.time)
