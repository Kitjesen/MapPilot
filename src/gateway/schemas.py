"""FastAPI request/response schemas for app/web Gateway contracts."""

from __future__ import annotations

import time
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, field_validator, model_validator

from runtime.contracts.products import ProductName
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


GoalSource = Literal[
    "coordinate",
    "map_click",
    "saved_location",
    "semantic",
    "frontier",
    "api",
]

GoalTargetType = Literal[
    "coordinate",
    "map_point",
    "saved_location",
    "semantic_target",
    "frontier",
]


class GoalRequest(BaseModel):
    x: float
    y: float
    z: float | None = None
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
    z: float | None = None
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
    z: float | None = None
    frame_id: MapFrameId = GATEWAY_MAP_FRAME_ID
    acceptance_radius_m: float | None = Field(default=None, gt=0, le=20)

    @field_validator("x", "y", "z")
    @classmethod
    def finite(cls, v: float | None) -> float | None:
        import math

        if v is not None and not math.isfinite(v):
            raise ValueError("must be finite")
        return v


class InstructionRequest(BaseModel):
    text: str = Field(min_length=1, max_length=1024)
    run_id: str | None = Field(default=None, max_length=128)
    control_only: bool = False
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)


class AgentTaskCancelRequest(BaseModel):
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)


class ConversationMapContext(BaseModel):
    model_config = ConfigDict(extra="forbid")
    map_id: str = Field(min_length=1, max_length=128)
    content_epoch: int = Field(gt=0, strict=True)
    selection: dict[Literal["min", "max"], tuple[FiniteFloat, FiniteFloat, FiniteFloat]] | None = None

    @field_validator("selection")
    @classmethod
    def valid_selection(cls, value):
        if value is not None and (set(value) != {"min", "max"}
                                  or any(a > b for a, b in zip(value["min"], value["max"]))):
            raise ValueError("selection requires ordered min/max coordinates")
        return value


class ConversationMessageRequest(BaseModel):
    enqueue: bool = False
    message_id: str = Field(min_length=1, max_length=128)
    text: str = Field(default="", max_length=8000)
    reply_to_message_id: str | None = Field(default=None, min_length=1, max_length=128)
    reply_quote: str | None = Field(default=None, min_length=1)
    client_id: str = Field(default="web", max_length=128)
    model: str | None = Field(default=None, min_length=1, max_length=256)
    reasoning: str = Field(default="default", min_length=1, max_length=32)
    permission_mode: Literal["read_only", "default", "full_access"] = "default"
    persona: str = Field(default="", max_length=2000)
    attachment_ids: list[str] = Field(default_factory=list, max_length=4)
    map_context: ConversationMapContext | None = None
    workspace_id: str | None = Field(default=None, min_length=1, max_length=64)

    @field_validator("message_id")
    @classmethod
    def reject_blank(cls, value: str) -> str:
        if not value.strip():
            raise ValueError("must not be blank")
        return value

    @field_validator("workspace_id")
    @classmethod
    def normalize_workspace_id(cls, value: str | None) -> str | None:
        if value is None:
            return None
        cleaned = value.strip()
        if not cleaned:
            raise ValueError("must not be blank")
        return cleaned

    @model_validator(mode="after")
    def require_content(self) -> ConversationMessageRequest:
        if not self.text.strip() and not self.attachment_ids:
            raise ValueError("text or attachments required")
        if any(not value.strip() or len(value) > 128 for value in self.attachment_ids):
            raise ValueError("invalid attachment id")
        if len(set(self.attachment_ids)) != len(self.attachment_ids):
            raise ValueError("duplicate attachment id")
        return self


class ConversationForkRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    message_id: str = Field(min_length=1, max_length=128)

    @field_validator("message_id")
    @classmethod
    def reject_blank(cls, value: str) -> str:
        if not value.strip():
            raise ValueError("must not be blank")
        return value


class ConversationQueueEditRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    text: str = Field(min_length=1, max_length=8000)


class ConversationUpdateRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    title: str | None = Field(default=None, min_length=1, max_length=80)
    archived: bool | None = Field(default=None, strict=True)

    @field_validator("title")
    @classmethod
    def reject_blank_title(cls, value: str | None) -> str | None:
        if value is not None:
            value = value.strip()
            if not value:
                raise ValueError("must not be blank")
        return value


class ConversationApprovalRequest(BaseModel):
    approved: bool = Field(strict=True)


class ConversationAttachmentRequest(BaseModel):
    model: str | None = Field(default=None, min_length=1, max_length=256)
    attachment_id: str = Field(min_length=1, max_length=128)
    name: str = Field(min_length=1, max_length=255)
    mime_type: str = Field(min_length=1, max_length=128)
    data_base64: str = Field(max_length=13981016)


class ModelConnectionTestRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    provider: str = Field(min_length=1, max_length=64)
    model: str | None = Field(default=None, min_length=1, max_length=256)

    @field_validator("provider")
    @classmethod
    def reject_blank_provider(cls, value: str) -> str:
        value = value.strip()
        if not value:
            raise ValueError("must not be blank")
        return value

    @field_validator("model")
    @classmethod
    def reject_blank_model(cls, value: str | None) -> str | None:
        if value is not None:
            value = value.strip()
            if not value:
                raise ValueError("must not be blank")
        return value


class ProviderKeyRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    provider: str = Field(min_length=1, max_length=64)
    api_key: str = Field(min_length=1, max_length=512)


class DefaultModelRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    model: str = Field(default="", max_length=256)


class BotProfileRequest(BaseModel):
    name: str = Field(min_length=1, max_length=64)
    shape: str = Field(default="orb", min_length=1, max_length=64)
    color: str = Field(default="graphite", min_length=1, max_length=64)
    size: Literal[48, 64] = 48
    instructions: str = Field(default="", max_length=2000)
    role: str = Field(default="", max_length=120)
    capabilities: list[str] = Field(default_factory=list, max_length=24)

    @field_validator("name", "shape", "color")
    @classmethod
    def reject_blank_identity(cls, value: str) -> str:
        value = value.strip()
        if not value:
            raise ValueError("must not be blank")
        return value

    @field_validator("instructions", "role", mode="before")
    @classmethod
    def coerce_none_text(cls, value: Any) -> Any:
        return "" if value is None else value

    @field_validator("instructions", "role")
    @classmethod
    def strip_text(cls, value: str) -> str:
        return value.strip()

    @field_validator("capabilities", mode="before")
    @classmethod
    def coerce_none_capabilities(cls, value: Any) -> Any:
        return [] if value is None else value

    @field_validator("capabilities")
    @classmethod
    def clean_capabilities(cls, value: list[str]) -> list[str]:
        cleaned = [item.strip() for item in value if item.strip()]
        if any(len(item) > 64 for item in cleaned):
            raise ValueError("capability entry too long")
        return cleaned


class AgentWorkspaceCreateRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    name: str = Field(min_length=1, max_length=80)
    branch: str | None = Field(default=None, min_length=1, max_length=160)
    base_revision: str = Field(default="HEAD", min_length=1, max_length=256)
    conversation_id: str | None = Field(default=None, min_length=1, max_length=128)

    @field_validator("name")
    @classmethod
    def workspace_name_not_blank(cls, value: str) -> str:
        value = value.strip()
        if not value:
            raise ValueError("must not be blank")
        return value


class AgentWorkspaceCheckpointRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    label: str = Field(min_length=1, max_length=120)
    message: str | None = Field(default=None, max_length=500)

    @field_validator("label")
    @classmethod
    def checkpoint_label_not_blank(cls, value: str) -> str:
        value = value.strip()
        if not value:
            raise ValueError("must not be blank")
        return value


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


class MapRenameRequest(BaseModel):
    old_name: str | None = Field(default=None, max_length=128)
    new_name: str | None = Field(default=None, max_length=128)


class MapSaveRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    name: str | None = Field(default=None, max_length=128)
    auto_process: bool = True
    request_id: str | None = Field(
        default=None,
        max_length=128,
        pattern=r"^[A-Za-z0-9_][A-Za-z0-9_-]*$",
    )


class MapReoptimizeRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    request_id: str = Field(max_length=128, pattern=r"^[A-Za-z0-9_][A-Za-z0-9_-]*$")


class NoGoRegion(BaseModel):
    model_config = ConfigDict(extra="forbid")
    id: str = Field(min_length=1, max_length=128, pattern=r"^[A-Za-z0-9_-]+$")
    min: tuple[FiniteFloat, FiniteFloat, FiniteFloat]
    max: tuple[FiniteFloat, FiniteFloat, FiniteFloat]
    label: str = Field(default="", max_length=128)
    kind: Literal["no_go", "glass"] = "no_go"


class NoGoRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    expected_content_epoch: int = Field(gt=0)
    region: NoGoRegion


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


class ServerInfo(GatewayResponseModel):
    api_version: str
    time: float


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


class ReadinessModuleStatus(GatewayResponseModel):
    ok: bool
    detail: dict[str, Any] | None = None
    error: str | None = None


class NavigationFrameMismatch(GatewayResponseModel):
    source: str
    expected_frame: str
    received_frame: str


class RuntimeDataFlowStageSummary(GatewayResponseModel):
    name: str
    inputs: list[str] = Field(default_factory=list)
    outputs: list[str] = Field(default_factory=list)
    owner: str
    frame_role: str
    map_dependency: str


class RuntimeFrameSummary(GatewayResponseModel):
    map: str = "map"
    odom: str = "odom"
    body: str = "body"
    model_base: str = "base_link"
    lidar: str = "lidar_link"
    real_lidar: str = "livox_frame"
    camera: str = "camera_link"
    simulator_world: str = "world"
    axis_convention: str = "x_forward_y_left_z_up"
    body_aliases: list[str] = Field(default_factory=lambda: ["base_link"])
    lidar_aliases: list[str] = Field(default_factory=lambda: ["livox_frame"])


class RuntimeFrameLinkSummary(GatewayResponseModel):
    parent: str
    child: str
    required: bool = True


class ReadinessLocalizationFrameSummary(GatewayResponseModel):
    runtime_contract: str | None = None
    odometry_frame_id: str | None = "unknown"
    registered_cloud_frame_id: str | None = None
    map_cloud_frame_id: str | None = None
    odometry_expected_frame_ids: list[str] = Field(default_factory=list)
    registered_cloud_expected_frame_ids: list[str] = Field(default_factory=list)
    map_cloud_expected_frame_ids: list[str] = Field(default_factory=list)
    observed_topic_frame_ids: dict[str, str] = Field(default_factory=dict)
    missing_required_topic_frame_ids: list[str] = Field(default_factory=list)
    ok: bool | None = None
    mismatches: list[NavigationFrameMismatch] = Field(default_factory=list)


class ReadinessLocalizationRuntime(GatewayResponseModel):
    state: str | None = None
    ready: bool | None = None
    pose_fresh: bool | None = None
    pose_freshness: str | None = None
    algorithm_healthy: bool | None = None
    runtime_contract: str | None = None
    frames: ReadinessLocalizationFrameSummary = Field(default_factory=ReadinessLocalizationFrameSummary)
    topic_allowed_frame_ids: dict[str, list[str]] = Field(default_factory=dict)
    topic_default_frame_ids: dict[str, str] = Field(default_factory=dict)
    required_topic_frame_ids: list[str] = Field(default_factory=list)
    runtime_data_flow_topics: list[str] = Field(default_factory=list)
    runtime_data_flow_stage_algorithm_interfaces: dict[str, list[str]] = Field(default_factory=dict)
    reasons: list[str] = Field(default_factory=list)
    error: str | None = None


class ReadinessNavigationRuntime(GatewayResponseModel):
    state: str | None = None
    can_accept_goal: bool | None = None
    blockers: list[str] = Field(default_factory=list)
    advisories: list[str] = Field(default_factory=list)
    active_cmd_source: str | None = None
    error: str | None = None


class ReadinessRuntimeBoundary(GatewayResponseModel):
    ok: bool | None = None
    declared: bool | None = None
    env: Literal["real", "sim"] | None = None
    product: ProductName | None = None
    state: Literal["active", "standby"] | None = None
    product_session_id: str | None = None
    simulation_only: bool | None = None
    data_source: str | None = None
    runtime_contract: str | None = None
    command_sink: str | None = None
    expected_command_sink: str | None = None
    frames: RuntimeFrameSummary = Field(default_factory=RuntimeFrameSummary)
    frame_links: dict[str, RuntimeFrameLinkSummary] = Field(default_factory=dict)
    topic_allowed_frame_ids: dict[str, list[str]] = Field(default_factory=dict)
    topic_default_frame_ids: dict[str, str] = Field(default_factory=dict)
    required_topic_frame_ids: list[str] = Field(default_factory=list)
    runtime_data_flow_topics: list[str] = Field(default_factory=list)
    resolved_runtime_data_flow: list[RuntimeDataFlowStageSummary] = Field(default_factory=list)
    runtime_data_flow_stage_algorithm_interfaces: dict[str, list[str]] = Field(default_factory=dict)
    blockers: list[str] = Field(default_factory=list)


class ReadinessRuntimeModeSummary(GatewayResponseModel):
    data_ready: bool | None = None
    motion_ready: bool | None = None
    non_motion_safe: bool | None = None
    active_cmd_source: str | None = None
    mission_state: str | None = None
    data_blockers: list[str] = Field(default_factory=list)


class ReadinessRuntimeSummary(GatewayResponseModel):
    localization: ReadinessLocalizationRuntime | None = None
    navigation: ReadinessNavigationRuntime | None = None
    boundary: ReadinessRuntimeBoundary | None = None
    safety: dict[str, Any] = Field(default_factory=dict)
    calibration: dict[str, Any] = Field(default_factory=dict)
    summary: ReadinessRuntimeModeSummary | None = None


class ReadinessProductContract(GatewayResponseModel):
    product: ProductName | None = None
    product_session_id: str | None = None
    command_output_mode: str | None = None
    hardware_control_boundary: str | None = None
    processes: list[str] = Field(default_factory=list)
    required_topics: list[str] = Field(default_factory=list)
    required_capabilities: list[str] = Field(default_factory=list)
    native_readiness_required: bool = False


class ReadinessResponse(GatewayResponseModel):
    schema_version: int
    status: str
    ready: bool
    startup_state: str | None = None
    critical_modules: list[str] = Field(default_factory=list)
    critical_failed_modules: list[str] = Field(default_factory=list)
    data_ready: bool
    motion_ready: bool
    non_motion_safe: bool
    modules: dict[str, ReadinessModuleStatus]
    module_count: int
    failed_modules: list[str]
    reasons: list[str]
    advisories: list[str] = Field(default_factory=list)
    product_contract: ReadinessProductContract = Field(default_factory=ReadinessProductContract)
    runtime: ReadinessRuntimeSummary = Field(default_factory=ReadinessRuntimeSummary)
    ts: float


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


class SceneGraphObject(GatewayResponseModel):
    id: str | None = None
    label: str = ""
    x: float | None = None
    y: float | None = None
    z: float | None = None
    confidence: float | None = None
    distance: float | None = None
    bbox: Any = None
    metadata: dict[str, Any] = Field(default_factory=dict)


class SceneGraphRelation(GatewayResponseModel):
    source: str | None = None
    target: str | None = None
    relation: str | None = None
    confidence: float | None = None
    metadata: dict[str, Any] = Field(default_factory=dict)


class SceneGraphRegion(GatewayResponseModel):
    id: str | None = None
    name: str | None = None
    label: str | None = None
    x: float | None = None
    y: float | None = None
    z: float | None = None
    polygon: Any = None
    metadata: dict[str, Any] = Field(default_factory=dict)


class SceneGraphResponse(GatewayResponseModel):
    schema_version: int = 1
    frame_id: str = GATEWAY_MAP_FRAME_ID
    ts: float | None = None
    objects: list[SceneGraphObject] = Field(default_factory=list)
    relations: list[SceneGraphRelation] = Field(default_factory=list)
    regions: list[SceneGraphRegion] = Field(default_factory=list)
    count: int = 0
    scene_graph: Any = None


class LocationEntry(GatewayResponseModel):
    name: str
    x: float
    y: float
    z: float
    yaw: float | None = None
    tags: list[str] = Field(default_factory=list)
    source: str | None = None
    ts: float | None = None
    map_id: str | None = None
    map_content_epoch: int | None = Field(default=None, ge=0, strict=True)
    frame_id: str = GATEWAY_MAP_FRAME_ID
    metadata: dict[str, Any] = Field(default_factory=dict)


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


class LocationUpsertRequest(BaseModel):
    name: str = Field(min_length=1, max_length=128)
    x: float | None = None
    y: float | None = None
    z: float = 0.0
    yaw: float | None = None
    tags: list[str] = Field(default_factory=list)
    source: str = Field(default="app", max_length=64)
    metadata: dict[str, Any] = Field(default_factory=dict)
    use_current_pose: bool = False
    map_id: str | None = Field(default=None, min_length=1, max_length=128)
    expected_map_content_epoch: int | None = Field(default=None, gt=0, strict=True)
    request_id: str | None = Field(default=None, max_length=128)
    client_id: str = Field(default="unknown", max_length=128)

    @field_validator("metadata")
    @classmethod
    def point_settings(cls, value: dict[str, Any]) -> dict[str, Any]:
        if "region" in value and (not isinstance(value["region"], str) or len(value["region"]) > 128):
            raise ValueError("region must be a name up to 128 characters")
        if "inspection" in value:
            value = {**value, "inspection": InspectionPointSettings.model_validate(value["inspection"]).model_dump()}
        return value

    @field_validator("x", "y", "z", "yaw")
    @classmethod
    def finite_optional(cls, v: float | None) -> float | None:
        import math

        if v is not None and not math.isfinite(v):
            raise ValueError("must be finite")
        return v

    @model_validator(mode="after")
    def require_coordinates_or_current_pose(self) -> LocationUpsertRequest:
        if (self.map_id is None) != (self.expected_map_content_epoch is None):
            raise ValueError("map_id and expected_map_content_epoch must be provided together")
        if self.map_id is not None and self.use_current_pose:
            raise ValueError("saved-map editing requires explicit coordinates")
        if not self.use_current_pose and (self.x is None or self.y is None):
            raise ValueError("x and y are required unless use_current_pose is true")
        return self


class LocationsResponse(GatewayResponseModel):
    schema_version: int = 1
    locations: list[LocationEntry] = Field(default_factory=list)
    count: int = 0
    frame_id: str = GATEWAY_MAP_FRAME_ID
    ts: float | None = None
    source: str = "tagged_locations"


class LocationOperationResponse(GatewayResponseModel):
    schema_version: int = 1
    ok: bool
    status: Literal["saved", "deleted", "not_found", "unavailable", "invalid", "error"]
    action: Literal["create", "update", "delete"]
    location: LocationEntry | None = None
    locations: LocationsResponse
    message: str | None = None
    error: str | None = None
    request_id: str | None = None
    client_id: str = "unknown"
    ts: float = Field(default_factory=time.time)


class PathPoint(GatewayResponseModel):
    x: float
    y: float
    z: float = 0.0
    yaw: float | None = None
    frame_id: str | None = None
    ts: float | None = None
    metadata: dict[str, Any] = Field(default_factory=dict)


InspectionFailurePolicy = Literal["stop", "retry", "skip"]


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


_UINT64_MAX = (1 << 64) - 1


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
    global_relocalization_supported: bool | None = None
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


class MapInfo(GatewayResponseModel):
    model_config = ConfigDict(extra="ignore")

    name: str
    content_epoch: int | None = None
    has_pcd: bool = False
    has_occupancy: bool = False
    has_octomap: bool = False
    can_activate: bool
    activation_blockers: list[str] = Field(default_factory=list)
    map_evidence: Literal["saved_rays", "preview", "none"] = "none"
    state: str | None = None
    is_active: bool = False
    size_mb: float | None = None
    patch_count: int = 0


class MapListResponse(GatewayResponseModel):
    model_config = ConfigDict(extra="ignore")

    schema_version: int = 1
    maps: list[MapInfo] = Field(default_factory=list)
    count: int = 0
    active: str = ""
    ts: float = Field(default_factory=time.time)


class MapSaveProcessingStep(GatewayResponseModel):
    model_config = ConfigDict(extra="ignore")

    performed: bool | None = None
    success: bool | None = None
    reason_code: str | None = None


class MapSaveProcessing(GatewayResponseModel):
    model_config = ConfigDict(extra="ignore")

    optimization: MapSaveProcessingStep | None = None
    cleanup: MapSaveProcessingStep | None = None


class MapSaveOperationStatus(GatewayResponseModel):
    """Customer-visible state of one durable map-save operation."""

    model_config = ConfigDict(extra="ignore")

    operation_id: str | None = None
    source_operation_id: str | None = None
    request_id: str | None = None
    map_id: str | None = None
    name: str | None = None
    state: str | None = None
    phase: str | None = None
    progress: float | None = None
    source_saved: bool | None = None
    reason: str | None = None
    reason_code: str | None = None
    message: str | None = None
    created_at: int | float | str | None = None
    updated_at: int | float | str | None = None
    completed_at: int | float | str | None = None
    started_at: int | float | str | None = None
    finished_at: int | float | str | None = None
    created_at_ns: int | None = None
    updated_at_ns: int | None = None
    completed_at_ns: int | None = None
    started_at_ns: int | None = None
    finished_at_ns: int | None = None
    ts: int | float | str | None = None
    cancel_requested: bool | None = None
    recovered: bool | None = None
    replayed: bool | None = None
    attempt: int | None = None
    processing: MapSaveProcessing | None = None


class MapSaveOperationResponse(MapSaveOperationStatus):
    """Narrow external response for map-save admission and operation queries."""

    model_config = ConfigDict(extra="ignore")

    schema_version: int = 1
    ok: bool
    success: bool | None = None
    accepted: bool | None = None
    status: str | None = None
    operation: MapSaveOperationStatus | None = None
    operations: list[MapSaveOperationStatus] | None = None
    count: int | None = None
    result: dict[str, Any] | None = None
    can_activate: bool | None = None
    occupancy_ok: bool | None = None
    octomap_ok: bool | None = None
    metadata_ok: bool | None = None
    semantic_ok: bool | None = None
    point_count: int | None = None
    slam_profile: str | None = None
    map_save_source: str | None = None


class MapLifecycleResponse(GatewayResponseModel):
    schema_version: int = 1
    ok: bool
    success: bool | None = None
    message: str | None = None
    status: Any = None
    reason_code: str | None = None
    name: str | None = None
    active: str | None = None
    old_name: str | None = None
    new_name: str | None = None
    octomap_ok: bool | None = None
    octomap_message: str | None = None
    occupancy_ok: bool | None = None
    occupancy_message: str | None = None
    can_activate: bool | None = None
    size: str | None = None
    restored_size: int | None = None
    replaced_backups_kept: int | None = None
    replaced_backups_pruned: int | None = None
    note: str | None = None
    errors: list[Any] | None = None
    warnings: list[Any] | None = None
    slam_profile: str | None = None
    source: str | None = None
    map_save_source: str | None = None
    relocalization_supported: bool | None = None
    saved_map_relocalization_supported: bool | None = None
    restart_recovery_supported: bool | None = None
    recovery_method: str | None = None
    dynamic_filter: Any = None
    maps: list[Any] | None = None
    live_cloud_reset: bool | None = None
    requested_map: str | None = None
    switch: str | None = None
    operator_command: str | None = None
    ts: float = Field(default_factory=time.time)


class MapPreviewResponse(GatewayResponseModel):
    model_config = ConfigDict(extra="ignore")

    schema_version: Literal[1] = 1
    name: str
    content_epoch: int = Field(gt=0, strict=True)
    frame_id: str | None = Field(default=None, min_length=1)
    count: int = Field(ge=0, le=24000, strict=True)
    total_points: int = Field(ge=0, strict=True)
    points: list[tuple[FiniteFloat, FiniteFloat, FiniteFloat]] = Field(max_length=24000)
    built_at_ms: int | None = Field(default=None, ge=0, strict=True)
    cleanup_state: Literal["unknown", "cleaned", "not_cleaned"] = "unknown"

    @model_validator(mode="after")
    def validate_point_counts(self) -> MapPreviewResponse:
        if self.count != len(self.points) or self.total_points < self.count:
            raise ValueError("Map preview point counts do not match the sample")
        return self


class MapPointsResponse(GatewayResponseModel):
    schema_version: int = 1
    protocol_version: int | None = None
    count: int
    layout: Literal["flat_xyz", "xyz_rows"] = "xyz_rows"
    frame_id: str = GATEWAY_MAP_FRAME_ID
    epoch: int | None = None
    sequence: int | None = None
    stamp_s: float | None = None
    stream_kind: Literal["cloud", "map", "scan", "reset"] | None = None
    source: str = "unknown"
    name: str | None = None
    content_epoch: int | None = Field(default=None, gt=0, strict=True)
    points: list[float] | list[tuple[float, float, float]] = Field(default_factory=list)
    bounds: dict[str, list[float]] | None = None
    ts: float = Field(default_factory=time.time)


class ServiceStatusResponse(GatewayResponseModel):
    schema_version: int = 1
    services: dict[str, str] = Field(default_factory=dict)
    service_details: dict[str, dict[str, Any]] = Field(default_factory=dict)
    readiness: dict[str, Any] = Field(default_factory=dict)
    field_readiness: dict[str, Any] = Field(default_factory=dict)
    service_groups: dict[str, list[str]] = Field(default_factory=dict)
    service_metadata: dict[str, dict[str, Any]] = Field(default_factory=dict)
    product_runtime: str = "native_dds"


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


