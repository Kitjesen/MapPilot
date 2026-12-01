"""Gateway Host module for REST, SSE, WebSocket, and MCP access.

Routes live under navigation, maps, and routes; generated API documentation is the
endpoint catalogue. Physical teleoperation uses ``/ws/teleop`` and native DDS.
"""

from __future__ import annotations

import json
import logging
import os
import threading
import time
from collections.abc import Collection, Mapping
from typing import TYPE_CHECKING, Any, Callable

from runtime.contracts.sensor_control import SensorControlResult
from runtime.module import Module
from runtime.msgs.map import MapObservationFrame, MapSceneFrame
from runtime.msgs.measurement import AcousticMeasurement, SemanticMeasurement, ThermalMeasurement
from runtime.msgs.nav import (
    ExplorationRunEvent,
    InspectionTaskEvent,
    NavigationGoalStatus,
    NavigationState,
    Odometry,
    Path,
)
from runtime.msgs.semantic import SceneGraph
from runtime.msgs.sensor import JointState, PointCloud2
from runtime.registry import register
from runtime.stream import In, Out

if TYPE_CHECKING:
    from fastapi.responses import JSONResponse

    from runtime.msgs.geometry import Twist
    from runtime.msgs.nav import OperatorMotionReceipt
    from runtime.status_provider import RuntimeStatusProvider

logger = logging.getLogger(__name__)


def stop_background_threads(gw: Any) -> None:
    """Stop Gateway background threads without eagerly importing lifecycle on module load."""
    from gateway.services.lifecycle import stop_background_threads as _stop_background_threads

    _stop_background_threads(gw)


def shutdown_teleop(gw: Any) -> None:
    """Release teleop state without eagerly importing teleop services on module load."""
    from gateway.services.teleop import shutdown_teleop as _shutdown_teleop

    _shutdown_teleop(gw)


def refresh_session_projection(gw: Any) -> Any:
    """Refresh session projection without eagerly importing session_view on module load."""
    from gateway.services.session_view import (
        refresh_session_projection as _refresh_session_projection,
    )

    return _refresh_session_projection(gw)


def reconcile_native_explore(gw: Any) -> Any:
    """Reconcile native explore state without eagerly importing session_view on module load."""
    from gateway.services.session_view import (
        reconcile_native_explore as _reconcile_native_explore,
    )

    return _reconcile_native_explore(gw)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def _env_float(name: str, default: float) -> float:
    try:
        return float(os.environ.get(name, str(default)))
    except (TypeError, ValueError):
        return default


def _compiled_setting(value: Any, *environment_names: str) -> str:
    """Prefer an explicitly compiled runtime value over process environment."""

    if value is not None:
        return str(value).strip()
    for name in environment_names:
        raw = os.environ.get(name)
        if raw is not None:
            return raw.strip()
    return ""


def _run_plan_setting(
    plan_value: Any,
    explicit_value: Any,
    *,
    field: str,
) -> str:
    """Return one RunPlan-owned value and reject conflicting fragments."""

    plan_text = str(plan_value or "").strip()
    explicit_text = str(explicit_value or "").strip()
    if explicit_text and plan_text and explicit_text != plan_text:
        raise ValueError(
            f"Gateway {field} conflicts with RunPlan: "
            f"explicit={explicit_text!r} plan={plan_text!r}"
        )
    return plan_text or explicit_text


# ---------------------------------------------------------------------------
# GatewayModule
# ---------------------------------------------------------------------------


@register("gateway", "fastapi", description="FastAPI gateway: REST+SSE+WebSocket teleop")
class GatewayModule(Module, layer=6):
    """HTTP/WebSocket gateway with typed APIs and thread-safe telemetry.

    In:  odometry, scene_graph, navigation_state
    Out: instruction, servo_target, mode_cmd
    """

    _RUNTIME_CACHE_ATTRS = frozenset(
        {
            "_odom",
            "_last_invalid_odometry",
            "_odom_timestamps",
            "_has_map_odom_tf",
        }
    )
    @staticmethod
    def resolve_webrtc_rotation() -> int:
        from runtime.config import get_config

        explicit = os.environ.get("LINGTU_WEBRTC_ROTATION", "").strip()
        if explicit:
            return int(explicit)
        if os.environ.get("LINGTU_CAMERA_PRE_ROTATED", "").strip().lower() in {
            "1", "true", "yes", "on",
        }:
            return 0
        return int(get_config().camera.rotate)

    def __getattr__(self, name: str) -> Any:
        if name in self._RUNTIME_CACHE_ATTRS:
            runtime_cache = self.__dict__.get("_runtime_cache")
            if runtime_cache is not None:
                return getattr(runtime_cache, name)
        raise AttributeError(f"{type(self).__name__!s} object has no attribute {name!r}")

    def __setattr__(self, name: str, value: Any) -> None:
        if name in type(self)._RUNTIME_CACHE_ATTRS and "_runtime_cache" in self.__dict__:
            setattr(self.__dict__["_runtime_cache"], name, value)
            return
        super().__setattr__(name, value)

    # -- Inputs (module ->cache) --------------------------------------------
    odometry: In[Odometry]
    joint_state: In[JointState]
    lidar_scan: In[PointCloud2]  # current raw LiDAR scan for /ws/scan
    map_observation: In[MapObservationFrame]  # scan-time registered geometry for viewing
    map_scene: In[MapSceneFrame]  # canonical layered map product
    localization_quality: In[float]  # ICP fitness from SlamBridge -lower=better
    # Canonical T_map_from_odom; converts odom coordinates into map coordinates.
    map_odom_tf: In[dict]
    scene_graph: In[SceneGraph]
    visual_servo_status: In[dict]
    navigation_state: In[NavigationState]
    navigation_goal_status: In[NavigationGoalStatus]
    exploration_run_event: In[ExplorationRunEvent]
    inspection_task_event: In[InspectionTaskEvent]
    global_path: In[Path]  # from Navigation
    local_path: In[Path]  # from LocalPlanner -obstacle-free local path
    native_traversability: In[dict[str, Any]]  # native control-risk grid via HostBus
    agent_message: In[dict]  # from SemanticPlanner -chat-facing messages
    gnss_fusion_health: In[dict]  # from SLAM GNSS/alignment diagnostics
    localization_status: In[dict]  # from SLAM health (cov_trace, iter_num, ...)
    tare_stats: In[dict]  # from TAREExplorerModule -exploration diag
    supervisor_state: In[dict]  # from ExplorationSupervisorModule -watchdog
    thermal: In[ThermalMeasurement]
    acoustic: In[AcousticMeasurement]
    semantic: In[SemanticMeasurement]
    sensor_control_state: In[SensorControlResult]

    # -- Outputs (client commands ->modules) --------------------------------
    instruction: Out[str]
    servo_target: Out[str]
    mode_cmd: Out[str]

    def __init__(
        self,
        port: int = 5050,
        host: str = "0.0.0.0",
        command_output_mode: str | None = None,
        hardware_control_boundary: str | None = None,
        product: str | None = None,
        run_plan: Any | None = None,
        product_session_id: str | None = None,
        frame_tree: Any | None = None,
        measurement_sensor_ids: Collection[str] = (),
        measurement_stale_timeout_s: float = 1.0,
        grpc_port: int = 5052,
        observations: Any | None = None,
        **kw,
    ):
        if kw:
            raise TypeError(
                "unsupported GatewayModule configuration field(s): "
                + ", ".join(sorted(kw))
            )
        super().__init__()
        from gateway.maps.status import EnvironmentMapFeedback
        from gateway.services.blackbox_recorder import BlackBoxRecorder
        from gateway.services.init_state import (
            init_cloud_and_frame_state,
            init_core_state,
            init_drift_watchdog_state,
            init_exploration_state,
            init_module_refs,
            init_recording_state,
            init_runtime_status_state,
            init_server_state,
        )
        from gateway.services.measurements import LatestMeasurements
        from gateway.services.teleop import init_teleop_state
        from gateway.services.traffic import DEFAULT_SSE_RASTER_MIN_INTERVAL_S
        from runtime.config import get_config

        self._measurements = LatestMeasurements(measurement_sensor_ids, measurement_stale_timeout_s)
        self._port = port
        self._host = host
        self._grpc_port = grpc_port
        self._observations = observations
        self._compiled_run_plan = run_plan
        if run_plan is not None:
            plan_host_config = getattr(run_plan, "host_config", None)
            if not isinstance(plan_host_config, Mapping):
                raise ValueError("Gateway RunPlan is missing host_config")
            self._compiled_command_output_mode = _run_plan_setting(
                plan_host_config.get("command_output_mode"),
                command_output_mode,
                field="command_output_mode",
            )
            self._compiled_hardware_control_boundary = _run_plan_setting(
                plan_host_config.get("hardware_control_boundary"),
                hardware_control_boundary,
                field="hardware_control_boundary",
            )
            self._compiled_product = _run_plan_setting(
                getattr(run_plan, "product", None),
                product,
                field="product",
            )
            if not self._compiled_product:
                raise ValueError("Gateway RunPlan is missing identity")
            self._compiled_env = str(getattr(run_plan, "env", "") or "").strip()
            self._host_config = dict(plan_host_config)
        else:
            self._compiled_command_output_mode = _compiled_setting(
                command_output_mode,
                "LINGTU_COMMAND_OUTPUT_MODE",
            )
            self._compiled_hardware_control_boundary = _compiled_setting(
                hardware_control_boundary,
                "LINGTU_HARDWARE_CONTROL_BOUNDARY",
            )
            self._compiled_product = _compiled_setting(
                product,
                "LINGTU_PRODUCT",
            )
            self._compiled_env = _compiled_setting(None, "LINGTU_ENV") or "real"
            self._host_config = {}
        native_environment = (
            getattr(run_plan, "native_process_environment", {})
            if run_plan is not None
            else {}
        )
        if self._compiled_env not in {"real", "sim"}:
            raise ValueError(
                f"Env must be 'real' or 'sim', received {self._compiled_env!r}"
            )
        self._compiled_product_session_id = _compiled_setting(
            product_session_id,
            "LINGTU_PRODUCT_SESSION_ID",
        )
        init_core_state(
            self,
            sse_raster_min_interval_s=max(
                0.0,
                _env_float(
                    "LINGTU_SSE_RASTER_MIN_INTERVAL_S",
                    DEFAULT_SSE_RASTER_MIN_INTERVAL_S,
                ),
            ),
        )
        init_teleop_state(
            self,
            max_speed=float(
                native_environment.get(
                    "LINGTU_TELEOP_MAX_SPEED_MPS",
                    _env_float("LINGTU_TELEOP_MAX_SPEED_MPS", 0.5),
                )
            ),
            max_yaw=float(
                native_environment.get(
                    "LINGTU_TELEOP_MAX_YAW_RATE",
                    _env_float("LINGTU_TELEOP_MAX_YAW_RATE", 1.0),
                )
            ),
            release_timeout=_env_float("LINGTU_TELEOP_RELEASE_TIMEOUT_S", 0.5),
        )

        init_module_refs(self)
        refresh_session_projection(self)
        init_recording_state(self)
        init_cloud_and_frame_state(self, frame_tree=frame_tree)
        self._environment_map_feedback = EnvironmentMapFeedback()

        self._go2rtc_upstream: str = os.environ.get(
            "LINGTU_GO2RTC_URL",
            "http://127.0.0.1:1984",
        )
        self._webrtc_upstream = os.environ.get("LINGTU_WEBRTC_URL", "")
        self._webrtc_status_file = os.environ.get("LINGTU_VIDEO_STATUS_FILE", "")
        self._webrtc_rotation = self.resolve_webrtc_rotation()
        self._webrtc_ice_servers = json.loads(os.environ.get("LINGTU_WEBRTC_ICE_SERVERS", "[]"))
        if not isinstance(self._webrtc_ice_servers, list) or not all(
            isinstance(server, dict) and "urls" in server for server in self._webrtc_ice_servers
        ):
            raise ValueError("LINGTU_WEBRTC_ICE_SERVERS must be a JSON list of ICE server objects")

        init_runtime_status_state(
            self,
            brainstem_health_cache_ttl_s=max(
                0.0,
                _env_float("LINGTU_BRAINSTEM_HEALTH_CACHE_S", 2.0),
            ),
        )

        init_drift_watchdog_state(
            self,
            enabled=os.environ.get("LINGTU_DRIFT_WATCHDOG", "1") not in ("0", "false", "False"),
            interval_s=float(os.environ.get("LINGTU_DRIFT_WATCHDOG_INTERVAL", "5")),
            v_limit=float(os.environ.get("LINGTU_DRIFT_WATCHDOG_V_LIMIT", "10")),
            cooldown_s=float(os.environ.get("LINGTU_DRIFT_WATCHDOG_COOLDOWN", "300")),
        )

        # Keep odometry evidence before the watchdog clears the runtime cache.
        self._blackbox = BlackBoxRecorder.from_env()

        init_exploration_state(self)
        init_server_state(self)

    # -- lifecycle ----------------------------------------------------------

    def set_system_handle(self, handle: Any) -> None:
        """Bind the assembled system so readiness can report critical failures."""

        self._system_handle = handle

    def set_runtime_status_provider(self, provider: RuntimeStatusProvider) -> None:
        """Bind read-only runtime status without giving Gateway orchestration control."""

        self._runtime_status_provider = provider

    def startup_readiness(self) -> str | None:
        """Require the externally visible HTTP server to be accepting traffic."""

        base_reason = super().startup_readiness()
        if base_reason is not None:
            return base_reason
        if self._defer_server:
            return None
        if self._server_error:
            return f"server_error:{self._server_error}"
        thread = self._server_thread
        if thread is None or not thread.is_alive():
            return "server_thread_not_running"
        server = self._server
        if server is None:
            return "server_not_created"
        if getattr(server, "started", False) is not True:
            return "server_not_started"
        return None

    def setup(self) -> None:
        from gateway.services.subscriptions import setup_subscriptions

        refresh_session_projection(self)
        reconcile_native_explore(self)
        # These shared modality ports carry multiple sensors. Do not coalesce
        # different sensor IDs in a single latest-delivery mailbox.
        self.thermal.subscribe(self._measurements.observe)
        self.acoustic.subscribe(self._measurements.observe)
        self.semantic.subscribe(self._measurements.observe)
        self.sensor_control_state.subscribe(self._measurements.apply_control)
        setup_subscriptions(self)

    def start(self) -> None:
        from gateway.routes.mode import ensure_mode_controller
        from gateway.services.lifecycle import start_background_threads

        super().start()
        ensure_mode_controller(self)
        refresh_session_projection(self)
        reconcile_native_explore(self)
        if self._stop_event.is_set():
            self._stop_event = threading.Event()
        start_background_threads(self)
        if self._recording.blackbox_autostart:
            threading.Thread(target=self._start_blackbox, name="blackbox-start", daemon=True).start()
        logger.info("GatewayModule started on %s:%d", self._host, self._port)

    def _start_blackbox(self) -> None:
        from gateway.services.recording import NativeRecordingError

        try:
            status = self._recording.ensure_blackbox()
            logger.info("blackbox recording: %s", status.get("session_id"))
        except NativeRecordingError as exc:
            logger.warning("blackbox not started: %s (%s)", exc.code, exc)

    def _drift_odom_diverged(
        self,
        odom: dict[str, Any],
    ) -> tuple[bool, float, float, float, float, bool]:
        from gateway.services.drift import odom_diverged

        return odom_diverged(self, odom)

    def _drift_current_odom_divergence(
        self,
    ) -> tuple[bool, float, float, float, float, bool]:
        from gateway.services.drift import current_odom_divergence

        return current_odom_divergence(self)

    def _drift_watchdog_loop(self, stop_event: threading.Event | None = None) -> None:
        from gateway.services.drift import watchdog_loop

        watchdog_loop(self, stop_event=stop_event)

    def _drift_report_divergence(
        self,
        *,
        xy: float,
        y_abs: float,
        v: float,
        stop_event: threading.Event | None = None,
    ) -> bool:
        """Report SLAM divergence without taking ProductControl ownership."""
        from gateway.services.drift import report_drift

        return report_drift(self, xy=xy, y_abs=y_abs, v=v, stop_event=stop_event)

    def stop(self) -> None:
        stop_background_threads(self)
        self._recording.close_streams()
        imu_monitor = self.__dict__.get("_imu_monitor")
        if imu_monitor is not None:
            imu_monitor.close()
        shutdown_teleop(self)
        super().stop()

    def on_system_modules(self, modules: dict[str, Any]) -> None:
        from gateway.services.module_refs import attach_module_refs

        attach_module_refs(self, modules)

    def _explorer_backend(self) -> str:
        from gateway.services.exploration import explorer_backend

        return explorer_backend(self)

    def _explorer_available(self) -> bool:
        from gateway.services.exploration import explorer_available

        return explorer_available(self)

    def _explorer_stop_available(self) -> bool:
        from gateway.services.exploration import explorer_stop_available

        return explorer_stop_available(self)

    def _explorer_unavailable_detail(self) -> dict[str, Any]:
        from gateway.services.exploration import explorer_unavailable_detail

        return explorer_unavailable_detail()

    def _begin_exploration(self) -> Any:
        from gateway.services.exploration import begin_exploration

        return begin_exploration(self)

    def _end_exploration(self) -> Any:
        from gateway.services.exploration import end_exploration

        return end_exploration(self)

    def _tare_status_payload(self) -> dict[str, Any]:
        from gateway.services.exploration import tare_status_payload

        return tare_status_payload(self)

    def _exploration_status_payload(self) -> dict[str, Any]:
        from gateway.services.exploration import exploration_status_payload

        return exploration_status_payload(self)

    def _exploration_start_readiness(self) -> dict[str, Any]:
        from gateway.services.exploration import exploration_start_readiness

        return exploration_start_readiness(self)

    # -- native teleop helpers -----------------------------------------------

    @property
    def _teleop_active(self) -> bool:
        from gateway.services.native_control import teleop_active as native_teleop_active

        return native_teleop_active()

    def publish_remote_velocity_request(
        self,
        twist: Twist,
        *,
        request_id: str | None = None,
        source_id: str | None = None,
        source_epoch: int | None = None,
        sequence: int | None = None,
    ) -> bool:
        from gateway.services.teleop import (
            publish_remote_velocity_request as teleop_publish_remote_velocity_request,
        )

        return teleop_publish_remote_velocity_request(
            self,
            twist,
            request_id=request_id,
            source_id=source_id,
            source_epoch=source_epoch,
            sequence=sequence,
        )

    def push_jpeg(self, jpeg_bytes: bytes) -> None:
        """Cache a frame produced by CameraJpegRelayModule."""
        with self._jpeg_lock:
            self._latest_jpeg = jpeg_bytes
            self._latest_jpeg_seq += 1

    # -- Module subscription callbacks -------------------------------------

    def _on_odometry(self, odom: Odometry) -> None:
        from gateway.services.odometry import handle_odometry

        handle_odometry(self, odom)

    def _on_icp_quality(self, q: float) -> None:
        try:
            self._icp_quality = float(q)
        except Exception as e:
            logger.debug("_on_icp_quality: failed to convert %r: %s", q, e)

    def _on_map_odom_tf(self, tf: dict) -> None:
        from gateway.services.pose_recovery import handle_map_odom_tf

        handle_map_odom_tf(self, tf)

    # Session state helpers

    def _session_detect_current_mode(self) -> tuple[str, str | None]:
        from gateway.services.session_view import detect_current_mode

        return detect_current_mode(self)

    def _session_uses_external_slam_none(self) -> bool:
        """True when an active session intentionally uses external sim odometry."""
        profile = str(self._session_slam_profile or "").strip().lower()
        return (
            profile == "none"
            and self._session_mode in ("mapping", "navigating", "exploring")
            and self._explorer_available()
        )

    def _session_snapshot(self) -> dict:
        from gateway.services.session_view import session_snapshot

        snapshot = session_snapshot(self)
        if not snapshot.get("product") and self._compiled_product:
            snapshot["product"] = self._compiled_product
        return snapshot

    def _on_lidar_scan(self, cloud: PointCloud2) -> None:
        self._cloud_viewer.on_lidar_scan(cloud)

    def _on_map_observation(self, frame: MapObservationFrame) -> None:
        self._cloud_viewer.on_map_observation(frame)

    def _on_map_scene(self, frame: MapSceneFrame | dict[str, Any]) -> None:
        self._environment_map_feedback.observe_scene(frame)
        self._cloud_viewer.on_map_scene(frame)

    @staticmethod
    def _slam_profile_from_status(status: dict | None) -> str:
        from gateway.services.slam_profile import slam_profile_from_status

        return slam_profile_from_status(status)

    def _get_slam_profile(self) -> str:
        from gateway.services.slam_profile import current_slam_profile

        return current_slam_profile(self)

    def _on_scene_graph(self, sg: SceneGraph) -> None:
        from gateway.services.event_handlers import handle_scene_graph

        handle_scene_graph(self, sg)

    def _on_visual_servo_status(self, status: dict) -> None:
        from gateway.services.event_handlers import handle_visual_servo_status

        handle_visual_servo_status(self, status)

    def _on_navigation_state(self, state: NavigationState) -> None:
        from gateway.navigation.status import handle_navigation_state

        handle_navigation_state(self, state)

    def _on_navigation_goal_status(self, status: NavigationGoalStatus) -> None:
        from gateway.navigation.status import handle_navigation_goal_status

        handle_navigation_goal_status(self, status)

    def _on_exploration_run_event(self, event: ExplorationRunEvent) -> None:
        from gateway.services.event_handlers import handle_exploration_run_event

        handle_exploration_run_event(self, event)

    def _on_inspection_task_event(self, event: InspectionTaskEvent) -> None:
        from gateway.services.event_handlers import handle_inspection_task_event

        handle_inspection_task_event(self, event)

    def _on_gnss_fusion_health(self, state: dict) -> None:
        from gateway.services.event_handlers import handle_gnss_fusion_health

        handle_gnss_fusion_health(self, state)

    def _on_localization_status(self, state: dict) -> None:
        from gateway.services.localization_status import handle_localization_status

        handle_localization_status(self, state)

    def _on_tare_stats(self, stats: dict) -> None:
        from gateway.services.event_handlers import handle_tare_stats

        handle_tare_stats(self, stats)

    def _on_exploration_supervisor(self, state: dict) -> None:
        from gateway.services.event_handlers import handle_exploration_supervisor

        handle_exploration_supervisor(self, state)

    def _on_global_path(self, path: Path | list) -> None:
        from gateway.services.viewer_events import handle_global_path

        handle_global_path(self, path)

    @staticmethod
    def _xyz_point(point: Any) -> tuple[float, float, float] | None:
        from gateway.services.viewer_events import xyz_point

        return xyz_point(point)

    def _on_local_path(self, path: Path) -> None:
        from gateway.services.viewer_events import handle_local_path

        handle_local_path(self, path)

    def _on_native_traversability(self, data: dict[str, Any]) -> None:
        from gateway.services.viewer_events import handle_native_traversability

        handle_native_traversability(self, data)

    def _on_joint_state(self, state: JointState) -> None:
        age_s = time.time() - state.ts
        if age_s > 2.0 or age_s < -1.0 or state.ts <= getattr(self, "_last_joint_state_stamp", 0.0):
            return
        self._last_joint_state_stamp = state.ts
        with self._state_lock:
            self._latest_joint_state = state
        payload = state.to_dict()
        payload.update(type="joint_state", stamp=state.ts, source_age_s=max(0.0, age_s))
        self.push_event(payload)

    def _on_agent_message(self, msg: dict) -> None:
        from gateway.services.event_handlers import handle_agent_message

        handle_agent_message(self, msg)

    def push_event(self, event: dict) -> None:
        from gateway.services.sse import push_event as sse_push_event

        sse_push_event(self, event)

    def _traffic_stats_snapshot(self) -> dict[str, Any]:
        from gateway.services.traffic import snapshot as traffic_snapshot

        return traffic_snapshot(self)

    def _command_stats_snapshot(self) -> dict[str, Any]:
        return self._command_journal.snapshot()

    def _publish_command_ack(
        self,
        payload: dict[str, Any],
        *,
        status_code: int | None = None,
    ) -> None:
        from gateway.services.commands import publish_command_ack

        publish_command_ack(self, payload, status_code=status_code)

    def _run_control_command(
        self,
        command: str,
        body: Any,
        action: Callable[[], Mapping[str, Any] | JSONResponse],
        *,
        success_status_code: int = 200,
    ) -> dict[str, Any] | JSONResponse:
        from gateway.services.commands import run_control_command

        return run_control_command(
            self, command, body, action, success_status_code=success_status_code
        )

    # -- teleop WebSocket state -----------------------------------------------

    def _teleop_client_connected(self) -> int:
        with self._teleop_clients_lock:
            self._teleop_clients += 1
            return self._teleop_clients

    def _teleop_client_disconnected(self) -> int:
        with self._teleop_clients_lock:
            self._teleop_clients = max(0, self._teleop_clients - 1)
            return self._teleop_clients

    def _teleop_client_count(self) -> int:
        with self._teleop_clients_lock:
            return self._teleop_clients

    def _teleop_on_velocity(
        self,
        vx_mps: float,
        vy_mps: float,
        yaw_rps: float,
        *,
        request_id: str | None = None,
        source_id: str = "gateway:teleop",
        source_epoch: int = 1,
        sequence: int = 1,
        manual_mode: bool = False,
        deadline_monotonic_s: float | None = None,
    ) -> bool:
        from gateway.services.teleop import (
            on_velocity as teleop_on_velocity,
        )
        from gateway.services.teleop import (
            on_velocity_with_request_id as teleop_on_velocity_with_request_id,
        )

        if (
            request_id is None
            and source_id == "gateway:teleop"
            and source_epoch == 1
            and sequence == 1
            and not manual_mode
            and deadline_monotonic_s is None
        ):
            return teleop_on_velocity(self, vx_mps, vy_mps, yaw_rps)
        return teleop_on_velocity_with_request_id(
            self,
            vx_mps,
            vy_mps,
            yaw_rps,
            request_id=request_id,
            source_id=source_id,
            source_epoch=source_epoch,
            sequence=sequence,
            manual_mode=manual_mode,
            deadline_monotonic_s=deadline_monotonic_s,
        )

    def _teleop_claim(
        self,
        *,
        source_id: str,
        source_epoch: int,
        sequence: int,
        lease_ttl_ms: int,
        request_id: str | None = None,
    ) -> OperatorMotionReceipt | bool | None:
        from gateway.services.teleop import claim as teleop_claim

        return teleop_claim(
            self,
            source_id=source_id,
            source_epoch=source_epoch,
            sequence=sequence,
            lease_ttl_ms=lease_ttl_ms,
            request_id=request_id,
        )

    def _teleop_release(
        self,
        *,
        source_id: str = "gateway:teleop",
        source_epoch: int = 1,
        sequence: int = 1,
        release_sequence: int | None = None,
        request_id: str | None = None,
        reason: str = "operator_hold",
    ) -> OperatorMotionReceipt | bool | None:
        from gateway.services.teleop import release as teleop_release

        return teleop_release(
            self,
            source_id=source_id,
            source_epoch=source_epoch,
            sequence=sequence,
            release_sequence=release_sequence,
            request_id=request_id,
            reason=reason,
        )

    # -- FastAPI app --------------------------------------------------------

    def _build_app(self):
        from gateway.app_factory import build_gateway_app

        return build_gateway_app(self)

    def _run_server(self, stop_event: threading.Event | None = None) -> bool:
        from gateway.services.server import run_server

        return run_server(self, stop_event=stop_event)

    # -- health -------------------------------------------------------------

    def health(self) -> dict[str, Any]:
        from gateway.services.inspection_task_lifecycle import ensure_inspection_task_timeline

        info = super().port_summary()
        traffic = self._traffic_stats_snapshot()
        commands = self._command_stats_snapshot()
        n_sse = traffic["sse"]["clients"]
        info["gateway"] = {
            "port": self._port,
            "sse_clients": n_sse,
            "teleop_clients": self._teleop_client_count(),
            "teleop_active": self._teleop_active,
            "has_odom": self._odom is not None,
            "has_sg": self._sg_json != "{}",
            "map_points": self._cloud_viewer.cache_point_count(),
            "traffic": traffic,
            "cloud": self._cloud_viewer.debug_snapshot(),
            "commands": commands,
            "inspection_task_projection": ensure_inspection_task_timeline(self).health(),
        }
        return info

    def clear_map_cloud_cache(self, reason: str = "manual_reset") -> None:
        self._environment_map_feedback.clear()
        self._cloud_viewer.clear(reason=reason)

    def clear_localization_runtime_cache(self, reason: str = "localization_restart") -> None:
        from gateway.services.pose_recovery import (
            clear_localization_runtime_cache as reset_localization_runtime_cache,
        )

        reset_localization_runtime_cache(self, reason=reason)

    # -- SLAM Hz measurement --------------------------------------------------

    def _get_slam_hz_cached(self) -> float:
        from gateway.services.slam_profile import cached_slam_hz

        return cached_slam_hz(self)
