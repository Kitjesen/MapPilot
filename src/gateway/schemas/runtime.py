"""Runtime contract, dataflow, readiness, and session Gateway schemas."""

from __future__ import annotations

import time
from typing import Any, Literal

from pydantic import BaseModel, Field

from lingtu.products import ProductName

from .common import GATEWAY_BODY_FRAME_ID, GATEWAY_MAP_FRAME_ID, GatewayResponseModel, MapFrameId

class RoutecheckLatestResponse(GatewayResponseModel):
    schema_version: int = 1
    ok: bool
    artifacts_root: str
    count: int = 0
    artifact_dir: str | None = None
    summary_path: str | None = None
    report_mtime: float | None = None
    report_age_s: float | None = None
    non_motion: bool | None = None
    simulation_only: bool | None = None
    real_robot_motion: bool | None = None
    cmd_vel_sent_to_hardware: bool | None = None
    gateway_used: bool | None = None
    driver_used: bool | None = None
    published: dict[str, Any] | None = None
    latest: dict[str, Any] | None = None
    reason: str | None = None
    ts: float


class RealRuntimeEvidenceLatestResponse(GatewayResponseModel):
    schema_version: int = 1
    ok: bool
    artifacts_root: str
    count: int = 0
    artifact_dir: str | None = None
    report_path: str | None = None
    report_mtime: float | None = None
    report_age_s: float | None = None
    max_age_s: float
    runtime_contract: str | None = None
    runtime_evidence_ok: bool = False
    simulation_only: bool | None = None
    real_robot_motion: bool | None = None
    cmd_vel_sent_to_hardware: bool | None = None
    blockers: list[str] = Field(default_factory=list)
    reason: str | None = None
    ts: float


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


class RuntimeTransform3D(GatewayResponseModel):
    parent: str
    child: str
    x: float
    y: float
    z: float
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


class RuntimeMessageFormatSummary(GatewayResponseModel):
    name: str
    frame_role: str
    required_fields: list[str] = Field(default_factory=list)
    note: str = ""


class RuntimeArtifactFormatSummary(GatewayResponseModel):
    name: str
    path: str
    artifact_type: str
    frame_role: str
    required_fields: list[str] = Field(default_factory=list)
    required_metadata: list[str] = Field(default_factory=list)
    note: str = ""


class RuntimeDataSourceSummary(GatewayResponseModel):
    name: str
    provider: str
    owns: list[str] = Field(default_factory=list)
    normalized_outputs: list[str] = Field(default_factory=list)
    command_sink: str
    source_outputs: list[str] = Field(default_factory=list)
    algorithm_entry_outputs: list[str] = Field(default_factory=list)
    algorithm_context_outputs: list[str] = Field(default_factory=list)
    lidar_extrinsic_profile: str | None = None
    slam_source: str = "not_declared"
    localization_source: str = "not_declared"
    mapping_source: str = "not_declared"


class RuntimeAlgorithmInterfaceSummary(GatewayResponseModel):
    name: str
    inputs: list[str] = Field(default_factory=list)
    outputs: list[str] = Field(default_factory=list)
    owner: str
    map_dependency: str


class RuntimeAdapterAliasSummary(GatewayResponseModel):
    source: str
    target: str
    msg_format: str
    scope: str = "adapter_only"
    note: str = ""


class RuntimeProductDataSourceBinding(GatewayResponseModel):
    product: str
    data_source: str
    mode: str
    note: str = ""


class RuntimeContractManifest(GatewayResponseModel):
    schema_version: str
    frames: RuntimeFrameSummary
    topics: dict[str, str] = Field(default_factory=dict)
    core_required_topics: list[str] = Field(default_factory=list)
    frame_links: dict[str, RuntimeFrameLinkSummary] = Field(default_factory=dict)
    lidar_extrinsics: dict[str, RuntimeTransform3D] = Field(default_factory=dict)
    runtime_data_flow: list[RuntimeDataFlowStageSummary] = Field(default_factory=list)
    resolved_runtime_data_flow: dict[str, list[RuntimeDataFlowStageSummary]] = Field(default_factory=dict)
    message_formats: dict[str, RuntimeMessageFormatSummary] = Field(default_factory=dict)
    topic_formats: dict[str, list[str]] = Field(default_factory=dict)
    artifact_formats: dict[str, RuntimeArtifactFormatSummary] = Field(default_factory=dict)
    topic_allowed_frame_ids: dict[str, list[str]] = Field(default_factory=dict)
    topic_default_frame_ids: dict[str, str] = Field(default_factory=dict)
    real_runtime_topic_allowed_frame_ids: dict[str, list[str]] = Field(default_factory=dict)
    real_runtime_topic_default_frame_ids: dict[str, str] = Field(default_factory=dict)
    real_runtime_required_topic_frame_ids: list[str] = Field(default_factory=list)
    real_runtime_required_endpoint_input_topics: list[str] = Field(default_factory=list)
    runtime_data_flow_topics: dict[str, list[str]] = Field(default_factory=dict)
    runtime_data_flow_stage_algorithm_interfaces: dict[str, list[str]] = Field(default_factory=dict)
    data_sources: dict[str, RuntimeDataSourceSummary] = Field(default_factory=dict)
    adapter_aliases: dict[str, list[RuntimeAdapterAliasSummary]] = Field(default_factory=dict)
    adapter_relays: dict[str, list[RuntimeAdapterAliasSummary]] = Field(default_factory=dict)
    algorithm_interfaces: dict[str, RuntimeAlgorithmInterfaceSummary] = Field(default_factory=dict)
    product_data_sources: dict[str, RuntimeProductDataSourceBinding] = Field(default_factory=dict)


class RuntimeDataflowPortSummary(GatewayResponseModel):
    module: str
    port: str
    direction: Literal["in", "out"]
    type: str | None = None
    msg_count: int = 0
    rate_hz: float = 0.0
    stale_ms: Any = None
    connected: bool | None = None
    callbacks: int | None = None


class RuntimeDataflowObservability(GatewayResponseModel):
    observable: bool
    observable_via: list[str] = Field(default_factory=list)
    module_port_candidates: list[RuntimeDataflowPortSummary] = Field(default_factory=list)
    gateway_channels: list[dict[str, Any]] = Field(default_factory=list)
    live_module_samples: bool = False
    has_fresh_module_sample: bool = False
    fresh_stale_ms_limit: float | None = None
    endpoint_topic_required: bool = False


class RuntimeDataflowCommunication(GatewayResponseModel):
    allowed: bool
    interfaces: list[dict[str, Any]] = Field(default_factory=list)
    arbitrary_publish_supported: bool = False
    policy: str


class RuntimeDataflowTokenEvidence(GatewayResponseModel):
    token: str
    kind: str
    observable: bool = False
    live: bool = False
    reason: str
    module_ports: list[RuntimeDataflowPortSummary] = Field(default_factory=list)
    gateway_channels: list[dict[str, Any]] = Field(default_factory=list)


class RuntimeDataflowStageEvidence(GatewayResponseModel):
    name: str
    owner: str | None = None
    frame_role: str | None = None
    map_dependency: str | None = None
    inputs: list[str] = Field(default_factory=list)
    outputs: list[str] = Field(default_factory=list)
    input_evidence: list[RuntimeDataflowTokenEvidence] = Field(default_factory=list)
    output_evidence: list[RuntimeDataflowTokenEvidence] = Field(default_factory=list)
    observable: bool = False
    live: bool = False
    status: str
    missing_inputs: list[str] = Field(default_factory=list)
    missing_outputs: list[str] = Field(default_factory=list)
    not_live_inputs: list[str] = Field(default_factory=list)
    not_live_outputs: list[str] = Field(default_factory=list)


class RuntimeDataflowTopicSummary(GatewayResponseModel):
    topic: str
    message_formats: list[str] = Field(default_factory=list)
    default_frame_id: str | None = None
    allowed_frame_ids: list[str] = Field(default_factory=list)
    required_for_real_runtime_frame_evidence: bool = False
    data_flow_stages: list[dict[str, Any]] = Field(default_factory=list)
    observability: RuntimeDataflowObservability
    communication: RuntimeDataflowCommunication
    inspection: dict[str, Any] = Field(default_factory=dict)


class RuntimeDataflowResponse(GatewayResponseModel):
    schema_version: int = 1
    ts: float
    authoritative: bool = False
    available: bool = False
    error: str | None = None
    run_plan: dict[str, Any] | None = None
    runtime_contract: str | None = None
    runtime_boundary: dict[str, Any] = Field(default_factory=dict)
    transport_layers: dict[str, Any] = Field(default_factory=dict)
    motion_path: dict[str, Any] = Field(default_factory=dict)
    endpoint_topic_required: bool = False
    module_ports: dict[str, Any] = Field(default_factory=dict)
    topics: list[RuntimeDataflowTopicSummary] = Field(default_factory=list)
    stage_evidence: list[RuntimeDataflowStageEvidence] = Field(default_factory=list)
    control_boundary: dict[str, Any] = Field(default_factory=dict)
    links: dict[str, str] = Field(default_factory=dict)


class RuntimeDataflowTopicDetailResponse(GatewayResponseModel):
    schema_version: int = 1
    ok: bool
    ts: float
    selector: str
    topic: RuntimeDataflowTopicSummary | None = None
    runtime_contract: str | None = None
    runtime_boundary: dict[str, Any] = Field(default_factory=dict)
    inspection: dict[str, Any] = Field(default_factory=dict)
    control_boundary: dict[str, Any] = Field(default_factory=dict)
    available_topics: list[str] = Field(default_factory=list)
    links: dict[str, str] = Field(default_factory=dict)
    error: str | None = None


class RuntimeDataflowSubscribeRequest(GatewayResponseModel):
    selector: str = Field(description="Canonical runtime topic or short alias")
    transport: Literal["gateway_sse"] = "gateway_sse"
    max_rate_hz: float | None = Field(default=None, ge=0.0)


class RuntimeDataflowSubscribeResponse(GatewayResponseModel):
    schema_version: Literal["lingtu.runtime_dataflow_subscription.v1"] = "lingtu.runtime_dataflow_subscription.v1"
    ok: bool
    ts: float
    read_only: bool = True
    endpoint_topic_required: bool = False
    arbitrary_publish_supported: bool = False
    publishes: list[str] = Field(default_factory=list)
    selector: str
    topic: str | None = None
    transport: Literal["gateway_sse"] = "gateway_sse"
    stream_url: str = ""
    event_types: list[str] = Field(default_factory=list)
    stream_interfaces: list[dict[str, Any]] = Field(default_factory=list)
    blockers: list[str] = Field(default_factory=list)
    links: dict[str, str] = Field(default_factory=dict)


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


class SessionResponse(GatewayResponseModel):
    mode: str
    runtime_mode: str | None = None
    profile: str | None = None
    teleop_avoid: bool | None = None
    explore_route: str | None = None
    env: Literal["real", "sim"] = "real"
    product: ProductName | None = None
    product_session_id: str | None = None
    slam_profile: str = "stopped"
    localization_backend: str | None = None
    health_source: str | None = None
    active_map: str | None = None
    saved_active_map: str | None = None
    map_has_pcd: bool = False
    map_has_octomap: bool = False
    can_activate: bool = False
    since: float | None = None
    icp_quality: float | None = None
    localizer_ready: bool = False
    localizer_algorithm_healthy: bool = False
    pose_fresh: bool | None = None
    pose_freshness: str = "unknown"
    map_state: str | None = None
    map_save_supported: bool = False
    map_save_source: str | None = None
    relocalization_supported: bool = True
    saved_map_relocalization_supported: bool | None = None
    restart_recovery_supported: bool | None = None
    recovery_method: str | None = None
    relocalization_state: str | None = None
    relocalization_progress: dict[str, Any] | None = None
    recovery_signal: str | None = None
    recovery_action: str | None = None
    exploration_blockers: list[str] = Field(default_factory=list)
    safety_clear: bool = True
    safety: dict[str, Any] | None = None
    explorer_backend: Literal["none", "tare"] = "none"
    explorer_available: bool = False
    explorer_unavailable_reason: str | None = None
    explorer_required_product: str | None = None


class ServiceStatusResponse(GatewayResponseModel):
    schema_version: int = 1
    services: dict[str, str] = Field(default_factory=dict)
    service_details: dict[str, dict[str, Any]] = Field(default_factory=dict)
    readiness: dict[str, Any] = Field(default_factory=dict)
    field_readiness: dict[str, Any] = Field(default_factory=dict)
    service_groups: dict[str, list[str]] = Field(default_factory=dict)
    service_metadata: dict[str, dict[str, Any]] = Field(default_factory=dict)
    product_runtime: str = "native_dds"


class RuntimeContractResponse(GatewayResponseModel):
    schema_version: int = 1
    source: str
    manifest: RuntimeContractManifest
    ts: float
