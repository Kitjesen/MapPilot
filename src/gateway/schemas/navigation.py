"""Navigation, control, safety, follow, localization, and SLAM Gateway schemas."""

from __future__ import annotations

import time
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, field_validator, model_validator

from lingtu.products import ProductName

from .common import (
    CommandReceipt,
    GATEWAY_BODY_FRAME_ID,
    GATEWAY_MAP_FRAME_ID,
    GatewayResponseModel,
    MapFrameId,
)
from .runtime import (
    NavigationFrameMismatch,
    RuntimeDataFlowStageSummary,
    RuntimeFrameLinkSummary,
    RuntimeFrameSummary,
)

GoalSource = Literal["coordinate", "map_click", "saved_location", "semantic", "frontier", "api"]
GoalTargetType = Literal["coordinate", "map_point", "saved_location", "semantic_target", "frontier"]

class GoalRequest(BaseModel):
    x: float
    y: float
    z: float = 0.0
    yaw: float | None = None
    frame_id: MapFrameId = GATEWAY_MAP_FRAME_ID
    instruction: str | None = None
    source: GoalSource = "coordinate"
    target_type: GoalTargetType = "coordinate"
    label: str | None = Field(default=None, max_length=128)
    acceptance_radius_m: float | None = Field(default=None, gt=0, le=20)
    max_speed_mps: float | None = Field(default=None, gt=0, le=5)
    metadata: dict[str, Any] = Field(default_factory=dict)
    task_id: str | None = Field(default=None, max_length=128)
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)

    @field_validator("x", "y", "z", "yaw")
    @classmethod
    def finite(cls, v: float | None) -> float | None:
        import math

        if v is not None and not math.isfinite(v):
            raise ValueError("must be finite")
        return v


class ClickNavRequest(BaseModel):
    x: float
    y: float
    z: float = 0.0
    yaw: float | None = None
    frame_id: MapFrameId = GATEWAY_MAP_FRAME_ID
    source: GoalSource = "map_click"
    target_type: GoalTargetType = "map_point"
    label: str | None = Field(default=None, max_length=128)
    acceptance_radius_m: float | None = Field(default=None, gt=0, le=20)
    max_speed_mps: float | None = Field(default=None, gt=0, le=5)
    metadata: dict[str, Any] = Field(default_factory=dict)
    task_id: str | None = Field(default=None, max_length=128)
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)

    @field_validator("x", "y", "z", "yaw")
    @classmethod
    def finite(cls, v: float | None) -> float | None:
        import math

        if v is not None and not math.isfinite(v):
            raise ValueError("must be finite")
        return v


class PlanPreviewRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    x: float
    y: float
    z: float = 0.0
    frame_id: MapFrameId = GATEWAY_MAP_FRAME_ID
    acceptance_radius_m: float | None = Field(default=None, gt=0, le=20)

    @field_validator("x", "y", "z")
    @classmethod
    def finite(cls, v: float) -> float:
        import math

        if not math.isfinite(v):
            raise ValueError("must be finite")
        return v


class GoalCandidateRequest(BaseModel):
    x: float | None = None
    y: float | None = None
    z: float = 0.0
    yaw: float | None = None
    frame_id: MapFrameId = GATEWAY_MAP_FRAME_ID
    source: GoalSource = "coordinate"
    target_type: GoalTargetType = "coordinate"
    label: str | None = Field(default=None, max_length=128)
    location_name: str | None = Field(default=None, min_length=1, max_length=128)
    acceptance_radius_m: float | None = Field(default=None, gt=0, le=20)
    max_speed_mps: float | None = Field(default=None, gt=0, le=5)
    metadata: dict[str, Any] = Field(default_factory=dict)
    preview: bool = True

    @field_validator("x", "y", "z", "yaw")
    @classmethod
    def finite_optional(cls, v: float | None) -> float | None:
        import math

        if v is not None and not math.isfinite(v):
            raise ValueError("must be finite")
        return v

    @model_validator(mode="after")
    def require_coordinates_or_location(self) -> GoalCandidateRequest:
        if self.location_name is None and (self.x is None or self.y is None):
            raise ValueError("x and y are required unless location_name is provided")
        return self


class SafetyEstopRequest(BaseModel):
    """Emergency-stop activation request."""

    model_config = ConfigDict(extra="forbid")

    enabled: bool
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str | None = Field(default=None, max_length=128)


class VisualServoRequest(BaseModel):
    mode: str = Field(default="find", max_length=16)
    target: str | None = Field(default=None, max_length=256)
    target_id: str | None = Field(default=None, max_length=128)
    require_confirmation: bool = Field(default=False)
    follow_task_id: str | None = Field(default=None, max_length=128)
    product_session_id: str | None = Field(default=None, max_length=128)
    force_active: bool = Field(default=False)
    reason: str = Field(default="operator_cancel", min_length=1, max_length=256)
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)

    @model_validator(mode="after")
    def validate_command(self) -> VisualServoRequest:
        self.mode = self.mode.strip().lower()
        if self.mode not in {"find", "follow", "stop"}:
            raise ValueError("mode must be find|follow|stop")
        if self.target is not None:
            self.target = self.target.strip()
        if self.target_id is not None:
            self.target_id = self.target_id.strip()
        if self.follow_task_id is not None:
            self.follow_task_id = self.follow_task_id.strip()
        if self.product_session_id is not None:
            self.product_session_id = self.product_session_id.strip()
        if self.target_id and self.mode != "follow":
            raise ValueError("target_id is only valid for follow")
        if (self.follow_task_id or self.product_session_id) and self.mode != "stop":
            raise ValueError("follow_task_id and product_session_id are only valid for stop")
        if self.force_active and self.mode != "stop":
            raise ValueError("force_active is only valid for stop")
        if bool(self.follow_task_id) != bool(self.product_session_id):
            raise ValueError("follow_task_id and product_session_id must be provided together")
        if self.mode == "find" and not self.target:
            raise ValueError("target is required for find")
        if self.mode == "follow" and not (self.target or self.target_id):
            if self.require_confirmation:
                self.target = "person"
            else:
                raise ValueError("target or target_id is required for follow")
        return self


class FollowTaskCancelRequest(BaseModel):
    """Cancel one Follow execution in its original Product run."""

    product_session_id: str = Field(min_length=1, max_length=128)
    reason: str = Field(default="operator_cancel", min_length=1, max_length=256)
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)


class FollowStopActiveRequest(BaseModel):
    """Safely stop whichever Follow task is currently active without requiring stored IDs."""

    reason: str = Field(default="operator_cancel", min_length=1, max_length=256)
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)


class FollowTargetConfirmRequest(BaseModel):
    follow_task_id: str = Field(min_length=1, max_length=128)
    product_session_id: str = Field(min_length=1, max_length=128)
    target_id: str = Field(min_length=1, max_length=128)
    observation_sequence: int = Field(ge=1)
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)


class StopRequest(BaseModel):
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)


class SwitchProfileRequest(StopRequest):
    name: str = Field(min_length=1)


class SelectPlannerRequest(StopRequest):
    name: Literal["scan"]


class CancelRequest(BaseModel):
    reason: str = Field(default="client_cancel", max_length=256)
    task_id: str | None = Field(default=None, max_length=128)
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)


class NavigationTaskPauseRequest(BaseModel):
    """Request a stop-confirmed pause for one stable navigation task."""

    reason: str = Field(default="operator_pause", min_length=1, max_length=256)
    task_id: str | None = Field(default=None, max_length=128)
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)


class NavigationTaskSpeedLimitRequest(BaseModel):
    max_speed_mps: float = Field(gt=0, allow_inf_nan=False)
    task_id: str | None = Field(default=None, max_length=128)
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)


class NavigationTaskResumeRequest(BaseModel):
    """Request continuation of the same paused navigation task."""

    reason: str = Field(default="operator_resume", min_length=1, max_length=256)
    task_id: str | None = Field(default=None, max_length=128)
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)


class ModeRequest(BaseModel):
    mode: str
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)

    @field_validator("mode")
    @classmethod
    def valid_mode(cls, v: str) -> str:
        if v not in ("manual", "autonomous", "estop"):
            raise ValueError(f"mode must be manual|autonomous|estop, got {v!r}")
        return v


class LeaseRequest(BaseModel):
    action: str
    client_id: str = Field(default="unknown", max_length=128)
    request_id: str | None = Field(default=None, max_length=128)
    ttl: float = Field(default=30.0, gt=0, le=3600)

    @field_validator("action")
    @classmethod
    def valid_action(cls, v: str) -> str:
        if v not in ("acquire", "release", "renew", "takeover"):
            raise ValueError(f"action must be acquire|release|renew|takeover, got {v!r}")
        return v


class LocalizationInitialPose(BaseModel):
    """Caller-provided body position and yaw in the active map frame."""

    model_config = ConfigDict(extra="forbid")

    x: float
    y: float
    yaw: float
    z: float = 0.0

    @field_validator("x", "y", "z", "yaw")
    @classmethod
    def finite(cls, value: float) -> float:
        import math

        if not math.isfinite(value):
            raise ValueError("must be finite")
        return value


class LocalizationRelocalizationRequest(BaseModel):
    """Request seeded or global localization on the Product-selected map."""

    model_config = ConfigDict(extra="forbid")

    map_name: str = Field(min_length=1, max_length=128)
    mode: Literal["seeded", "global"]
    initial_pose: LocalizationInitialPose | None = None
    request_id: str | None = Field(
        default=None,
        max_length=128,
        pattern=r"^[A-Za-z0-9_][A-Za-z0-9_-]*$",
    )

    @model_validator(mode="after")
    def validate_mode_payload(self) -> LocalizationRelocalizationRequest:
        if self.mode == "seeded" and self.initial_pose is None:
            raise ValueError("initial_pose is required when mode=seeded")
        if self.mode == "global" and self.initial_pose is not None:
            raise ValueError("initial_pose is not allowed when mode=global")
        return self


class LocalizationMapTrackingRequest(BaseModel):
    """Request continuous correction against the Product-selected map."""

    model_config = ConfigDict(extra="forbid")

    map_name: str = Field(min_length=1, max_length=128)
    request_id: str | None = Field(
        default=None,
        max_length=128,
        pattern=r"^[A-Za-z0-9_][A-Za-z0-9_-]*$",
    )


class ConstructedGoalTarget(GatewayResponseModel):
    schema_version: int = 1
    x: float
    y: float
    z: float = 0.0
    yaw: float | None = None
    frame_id: str = GATEWAY_MAP_FRAME_ID
    source: str = "coordinate"
    target_type: str = "coordinate"
    label: str | None = None
    location_name: str | None = None
    acceptance_radius_m: float | None = None
    max_speed_mps: float | None = None
    metadata: dict[str, Any] = Field(default_factory=dict)
    ts: float | None = None


class BodyCommandResponse(GatewayResponseModel):
    schema_version: int = 1
    ok: bool
    command: CommandReceipt
    accepted: bool
    stage: str
    execution_confirmed: bool
    native_ack: dict[str, Any]


class ControlCommandResponse(GatewayResponseModel):
    schema_version: int = 1
    ok: bool = True
    status: str
    command: CommandReceipt
    task_id: str | None = None
    native_request_id: str | None = None
    native_ack: dict[str, Any] | None = None
    goal: list[float] | None = None
    yaw: float | None = None
    frame_id: str | None = None
    instruction: str | None = None
    mode: str | None = None
    reason: str | None = None
    operation: str | None = None
    accepted: bool | None = None
    executor: str | None = None
    run_id: str | None = None
    state: str | None = None
    task_status: dict[str, Any] | None = None
    stop_confirmed: bool | None = None
    execution_confirmed: bool | None = None
    motor_confirmed: bool | None = None
    target: ConstructedGoalTarget | None = None


class SafetyEstopResponse(GatewayResponseModel):
    active: bool
    enabled: bool
    timestamp: float
    accepted: bool = True
    replay: bool = False
    request_id: str | None = None
    client_id: str = "unknown"
    control_boundary: str | None = None
    message: str = ""
    command: CommandReceipt | None = None


class LeaseResponse(GatewayResponseModel):
    schema_version: int = 1
    ok: bool = True
    status: str
    command: CommandReceipt
    holder: str | None = None
    active: bool | None = None
    expires_in: float | None = None


class PathPoint(GatewayResponseModel):
    x: float
    y: float
    z: float = 0.0
    yaw: float | None = None
    frame_id: str | None = None
    ts: float | None = None
    metadata: dict[str, Any] = Field(default_factory=dict)


class RobotPoseSummary(GatewayResponseModel):
    x: float
    y: float
    z: float = 0.0
    yaw: float | None = None
    vx: float | None = None
    vy: float | None = None
    wz: float | None = None
    frame_id: str | None = None
    ts: float | None = None


class PathResponse(GatewayResponseModel):
    schema_version: int = 1
    path: list[PathPoint] = Field(default_factory=list)
    robot: RobotPoseSummary | None = None
    count: int = 0
    frame_id: str = GATEWAY_MAP_FRAME_ID
    ts: float | None = None
    source: str = "gateway_cache"


class DdsTwistSnapshot(GatewayResponseModel):
    frame_id: str = GATEWAY_BODY_FRAME_ID
    linear: dict[str, float] = Field(default_factory=dict)
    angular: dict[str, float] = Field(default_factory=dict)
    active_source: str = "none"
    evidence_stage: str = "unavailable"
    final_output_confirmed: bool = False
    output_sequence: int = 0
    ts: float | None = None
    operator_motion: dict[str, Any] | None = None


class NavigationDdsSnapshotResponse(GatewayResponseModel):
    schema_version: str = "lingtu.navigation.dds_snapshot.v1"
    global_path: PathResponse
    local_path: PathResponse
    cmd_vel: DdsTwistSnapshot | None = None
    nav_endpoint: dict[str, Any] | None = None
    traversability_endpoint: dict[str, Any] | None = None
    navigation_state: dict[str, Any] = Field(default_factory=dict)
    ts: float
    source: str = "gateway_navigation_cache"


class PlanPreviewResponse(GatewayResponseModel):
    schema_version: int = 1
    ok: bool = True
    feasible: bool = False
    frame_id: str = GATEWAY_MAP_FRAME_ID
    start: PathPoint | None = None
    goal: PathPoint
    path: list[PathPoint] = Field(default_factory=list)
    count: int = 0
    distance_m: float | None = None
    plan_ms: float | None = None
    planner: str | None = None
    source: str = "native_nav"
    reasons: list[str] = Field(default_factory=list)
    error: str | None = None
    ts: float


class GoalCandidateResponse(GatewayResponseModel):
    schema_version: int = 1
    ok: bool = True
    status: str
    target: ConstructedGoalTarget | None = None
    preview: PlanPreviewResponse | None = None
    reasons: list[str] = Field(default_factory=list)
    error: str | None = None
    ts: float


class NavigationRuntimeBoundary(GatewayResponseModel):
    ok: bool = True
    declared: bool = False
    env: Literal["real", "sim"] | None = None
    product: ProductName | None = None
    state: Literal["active", "standby"] | None = None
    product_session_id: str | None = None
    data_source: str | None = None
    runtime_contract: str | None = None
    simulation_only: bool | None = None
    command_sink: str | None = None
    expected_command_sink: str | None = None
    slam_source: str | None = None
    localization_source: str | None = None
    mapping_source: str | None = None
    frames: RuntimeFrameSummary = Field(default_factory=RuntimeFrameSummary)
    frame_links: dict[str, RuntimeFrameLinkSummary] = Field(default_factory=dict)
    topic_allowed_frame_ids: dict[str, list[str]] = Field(default_factory=dict)
    topic_default_frame_ids: dict[str, str] = Field(default_factory=dict)
    required_topic_frame_ids: list[str] = Field(default_factory=list)
    runtime_data_flow_topics: list[str] = Field(default_factory=list)
    resolved_runtime_data_flow: list[RuntimeDataFlowStageSummary] = Field(default_factory=list)
    runtime_data_flow_stage_algorithm_interfaces: dict[str, list[str]] = Field(default_factory=dict)
    blockers: list[str] = Field(default_factory=list)


class LocalizationFrameSummary(GatewayResponseModel):
    runtime_contract: str | None = None
    odometry_frame_id: str = "unknown"
    registered_cloud_frame_id: str | None = None
    map_cloud_frame_id: str | None = None
    odometry_expected_frame_ids: list[str] = Field(default_factory=list)
    registered_cloud_expected_frame_ids: list[str] = Field(default_factory=list)
    map_cloud_expected_frame_ids: list[str] = Field(default_factory=list)
    observed_topic_frame_ids: dict[str, str] = Field(default_factory=dict)
    missing_required_topic_frame_ids: list[str] = Field(default_factory=list)
    ok: bool = True
    mismatches: list[NavigationFrameMismatch] = Field(default_factory=list)


class LocalizationStatusResponse(GatewayResponseModel):
    schema_version: int
    state: str
    ready: bool
    has_odometry: bool
    odometry: Any = None
    session_mode: str | None = None
    active_map: str | None = None
    icp_quality: float = 0.0
    reported_state: Any = None
    confidence: float | None = None
    algorithm_healthy: bool = False
    backend: str | None = None
    health_source: str | None = None
    pose_fresh: bool | None = None
    pose_freshness: str = "unknown"
    stale_odometry: bool = False
    odom_age_ms: float | None = None
    cloud_age_ms: float | None = None
    degeneracy: str | None = None
    ltlio_degeneracy: dict[str, Any] | None = None
    icp_fitness: float | None = None
    degeneracy_detected: bool | None = None
    effective_ratio: float | None = None
    condition_number: float | None = None
    min_eigenvalue: float | None = None
    max_eigenvalue: float | None = None
    degenerate_dof_count: int | None = None
    pos_cov_trace: float | None = None
    ieskf_iter_num: int | None = None
    ieskf_converged: bool | None = None
    map_cloud_fresh: bool | None = None
    status_target_hz: float | None = None
    imu_input_hz: float | None = None
    lidar_input_hz: float | None = None
    slam_tick_hz: float | None = None
    processed_scan_hz: float | None = None
    runtime_instance_id: str | None = None
    observation_sequence: int | None = None
    registered_points: int | None = None
    map_points: int | None = None
    imu_buffer: int | None = None
    lidar_buffer: int | None = None
    imu_batch: int | None = None
    dropped_lidar_frames: int | None = None
    dropped_imu_frames: int | None = None
    scan_start_s: float | None = None
    scan_end_s: float | None = None
    last_imu_s: float | None = None
    sync_wait_count: int | None = None
    imu_rollback_count: int | None = None
    lidar_rollback_count: int | None = None
    map_loaded: bool | None = None
    map_tracking: dict[str, Any] = Field(default_factory=dict)
    map_frame_jump: bool | None = None
    map_frame_jump_sequence: int | None = None
    scene_mode: str | None = None
    gnss_fusion_health: dict[str, Any] = Field(default_factory=dict)
    map_odom_tf: dict[str, Any] | None = None
    has_map_odom_tf: bool = False
    map_state: str | None = None
    map_save_supported: bool | None = None
    map_save_source: str | None = None
    relocalization_supported: bool = True
    saved_map_relocalization_supported: bool | None = None
    restart_recovery_supported: bool | None = None
    recovery_method: str | None = None
    relocalization_state: str | None = None
    relocalization_progress: dict[str, Any] | None = None
    recovery_signal: str | None = None
    recovery_action: str | None = None
    localizer_health: str | None = None
    localizer_health_raw: str | None = None
    localizer_health_source: str | None = None
    localizer_health_topic_age_ms: float | None = None
    localizer_health_fitness: float | None = None
    localizer_health_iter: int | None = None
    localizer_health_cov_trace: float | None = None
    ts: float | None = None
    diag_received_ts: float | None = None
    diag_age_ms: float | None = None
    runtime: NavigationRuntimeBoundary
    frames: LocalizationFrameSummary
    can_relocalize: bool = False
    reasons: list[str] = Field(default_factory=list)
    raw: dict[str, Any] = Field(default_factory=dict)


class NavigationTaskState(GatewayResponseModel):
    state: Literal[
        "IDLE",
        "PLANNING",
        "EXECUTING",
        "RECOVERING",
        "PAUSED",
        "SUCCESS",
        "FAILED",
        "CANCELLED",
        "UNKNOWN",
    ]
    task_id: str
    reason: str


class NavigationGoalAdmission(GatewayResponseModel):
    state: Literal["ACCEPTING", "BLOCKED", "UNKNOWN"]
    reason: str


class NavigationControlState(GatewayResponseModel):
    authority: Literal["AUTONOMY", "OPERATOR", "NONE", "UNKNOWN"]
    resume_required: bool
    reason: str


class NavigationMotionState(GatewayResponseModel):
    permission: Literal["CLEAR", "HELD", "ESTOPPED", "UNKNOWN"]
    observation: Literal["MOVING", "QUIET", "UNKNOWN"]
    stop_confirmation: Literal[
        "NOT_REQUESTED",
        "PENDING",
        "CONFIRMED",
        "FAILED",
        "UNKNOWN",
    ]
    reason: str


class NavigationStatusResponse(GatewayResponseModel):
    schema_version: Literal[3] = 3
    task: NavigationTaskState
    goal_admission: NavigationGoalAdmission
    control: NavigationControlState
    motion: NavigationMotionState
    ts: float


class NavigationGoalStatusQueryResponse(GatewayResponseModel):
    schema_version: int = 1
    found: bool
    request_id: str
    status: dict[str, Any] | None = None
    reason: str = ""
    ts: float = Field(default_factory=time.time)


class NavigationTaskStatusQueryResponse(GatewayResponseModel):
    schema_version: int = 1
    found: bool
    task_id: str
    request_id: str = ""
    status: dict[str, Any] | None = None
    source: Literal["", "live_gateway_cache", "durable_task_ledger", "durable_native_goal_status"] = ""
    evidence_status: str = ""
    reason: str = ""
    ts: float = Field(default_factory=time.time)


class SlamStatusResponse(GatewayResponseModel):
    mode: str
    native_mode: str | None = None
    services: dict[str, str] = Field(default_factory=dict)
    service_details: dict[str, dict[str, Any]] = Field(default_factory=dict)
    service_groups: dict[str, list[str]] = Field(default_factory=dict)
    service_metadata: dict[str, dict[str, Any]] = Field(default_factory=dict)
    product_runtime: str = "native_dds"
    manual_systemctl_required: bool = False


class LocalizationOperationResponse(GatewayResponseModel):
    """Stable result envelope for localization domain commands."""

    schema_version: int = 1
    ok: bool
    success: bool
    map_name: str | None = None
    mode: Literal["seeded", "global", "tracking"] | None = None
    request_id: str | None = None
    message: str | None = None
    quality: float | None = None
    details: dict[str, Any] | None = None
    ts: float = Field(default_factory=time.time)
