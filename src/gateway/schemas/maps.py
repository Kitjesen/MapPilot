"""Map lifecycle, annotations, locations, scene graph, and exploration Gateway schemas."""

from __future__ import annotations

import time
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, field_validator, model_validator

from .common import GATEWAY_MAP_FRAME_ID, GatewayResponseModel, MapFrameId
from .inspection import InspectionPointSettings

class DirectedExplorationTargetRequest(BaseModel):
    """Explicit native TARE direction intent; never a navigation goal."""

    model_config = ConfigDict(extra="forbid")

    x: float
    y: float
    ttl_s: float = Field(default=30.0, gt=0.0, le=120.0)
    reason: str = Field(default="operator_directed_explore", min_length=1, max_length=256)
    request_id: str | None = Field(default=None, max_length=128)

    @field_validator("x", "y", "ttl_s")
    @classmethod
    def finite(cls, value: float) -> float:
        """Reject non-finite operator coordinates and TTLs."""
        import math

        if not math.isfinite(value):
            raise ValueError("must be finite")
        return value

    @field_validator("reason")
    @classmethod
    def normalized_reason(cls, value: str) -> str:
        """Keep the native audit reason non-empty after whitespace cleanup."""
        reason = value.strip()
        if not reason:
            raise ValueError("must not be blank")
        return reason


class DirectedExplorationClearRequest(BaseModel):
    """Explicit native TARE direction-intent clear request."""

    model_config = ConfigDict(extra="forbid")

    reason: str = Field(default="operator_clear_directed_explore", min_length=1, max_length=256)
    request_id: str | None = Field(default=None, max_length=128)

    @field_validator("reason")
    @classmethod
    def normalized_reason(cls, value: str) -> str:
        """Keep the native audit reason non-empty after whitespace cleanup."""
        reason = value.strip()
        if not reason:
            raise ValueError("must not be blank")
        return reason


class ExplorationStartRequest(BaseModel):
    """Idempotent request to start one finite Explore execution."""

    model_config = ConfigDict(extra="forbid")

    request_id: str | None = Field(default=None, max_length=128)


class ExplorationRunCommandRequest(BaseModel):
    """One idempotent pause, resume, or finish request for an Explore run."""

    model_config = ConfigDict(extra="forbid")

    request_id: str | None = Field(default=None, max_length=128)
    reason: str | None = Field(default=None, min_length=1, max_length=256)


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


class TemporalSemanticRequest(BaseModel):
    embedding: list[float] | None = None
    since: str | None = Field(default=None, max_length=64)
    top_k: int = Field(default=10, ge=1, le=1000)
    label: str | None = Field(default=None, max_length=128)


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


class TemporalMemoryResponse(GatewayResponseModel):
    observations: list[Any] = Field(default_factory=list)
    count: int = 0


class DirectedExplorationIntent(GatewayResponseModel):
    """The native TARE direction preference currently accepted by Gateway."""

    active: bool
    x: float | None = None
    y: float | None = None
    ttl_s: float | None = None
    product_session_id: str
    frame_id: MapFrameId = GATEWAY_MAP_FRAME_ID
    reason: str
    request_id: str | None = None


class DirectedExplorationResponse(GatewayResponseModel):
    """Accepted explicit native TARE direction-intent operation."""

    schema_version: int = 1
    ok: Literal[True] = True
    accepted: bool
    status: Literal["accepted", "cleared"]
    intent: DirectedExplorationIntent
    native: dict[str, Any] = Field(default_factory=dict)


class ExplorationCommandResponse(GatewayResponseModel):
    schema_version: str | int | None = None
    ok: bool | None = None
    accepted: bool | None = None
    request_id: str | None = None
    exploration_run_id: str | None = None
    replay: bool = False
    admission: str | None = None
    state: str | None = None
    reason: str | None = None
    terminal: bool = False
    motion_stop: dict[str, Any] = Field(default_factory=dict)
    native: dict[str, Any] | None = None
    status: Any = None


class ExplorationRunResponse(GatewayResponseModel):
    """Admission receipt or durable projection for one Explore execution."""

    model_config = ConfigDict(extra="ignore")

    schema_version: str = "lingtu.explore.run.v1"
    ok: bool = True
    found: bool = True
    accepted: bool | None = None
    request_id: str | None = None
    exploration_run_id: str
    replay: bool = False
    admission: str | None = None
    state: str | None = None
    state_available: bool = False
    state_source: str | None = None
    phase: str | None = None
    transition: dict[str, Any] | None = None
    continuity: dict[str, Any] | None = None
    reason: str = ""
    terminal: bool = False
    can_resume: bool = False
    motion_stop: dict[str, Any] = Field(default_factory=dict)
    identity: dict[str, Any] | None = None
    native: dict[str, Any] | None = None
    status: Any = None


class ExplorationRunListResponse(GatewayResponseModel):
    """Bounded recent Explore executions and projection health."""

    schema_version: Literal["lingtu.explore.run.list.v1"] = (
        "lingtu.explore.run.list.v1"
    )
    runs: list[ExplorationRunResponse] = Field(default_factory=list)
    health: dict[str, Any] = Field(default_factory=dict)


class ExplorationStatusResponse(GatewayResponseModel):
    available: bool
    backend: Literal["none", "tare"] = "none"
    exploring: bool = False
    frontier_count: int = 0
    can_start: bool = False
    blockers: list[str] = Field(default_factory=list)
    advisories: list[str] = Field(default_factory=list)
    navigation: dict[str, Any] = Field(default_factory=dict)
    run_projection: dict[str, Any] = Field(default_factory=dict)
    reason: str | None = None
    required_product: str | None = None
    supported_products: list[str] | None = None
    action: str | None = None
    tare: dict[str, Any] | None = None
    supervisor: dict[str, Any] | None = None
