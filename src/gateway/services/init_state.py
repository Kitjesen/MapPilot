"""GatewayModule initialization helpers.

These helpers keep GatewayModule.__init__ readable. They only set process-local
state; anything that starts threads or talks to devices belongs in lifecycle or
runtime services.
"""

from __future__ import annotations

import asyncio
import threading
import time
from collections import OrderedDict
from typing import Any

from gateway.services.commands import CommandJournal, ControlLease
from gateway.services.inspection_task_lifecycle import create_inspection_task_timeline
from gateway.services.loc_cache import LocCache
from gateway.services.recording import NativeRecordingService
from gateway.services.traffic import DEFAULT_SSE_QUEUE_MAXSIZE
from localization.service import Localization
from runtime.tf.tree import FrameTree


class _NullBlackBox:
    """No-op blackbox stub; native lingtu_gateway / recording_core own blackbox capture."""

    def record(self, *_args: Any, **_kwargs: Any) -> None:
        return None

    def health(self) -> dict[str, Any]:
        return {"enabled": False, "owner": "rust_gateway"}


class _NullCloudViewer:
    """No-op cloud viewer stub; pure-Rust lingtu_gateway owns PCLD cloud/scan streaming."""

    def cache_point_count(self) -> int:
        return 0

    def map_summary(self) -> dict[str, Any]:
        return {"live_points": 0, "live_cloud_frames": 0}

    def debug_snapshot(self, **_kwargs: Any) -> dict[str, Any]:
        return {"owner": "rust_gateway", "cache_points": 0}

    def traffic_snapshot(self) -> dict[str, Any]:
        empty = {"clients": 0, "queue_maxsize": None, "drop_policy": "drop_oldest"}
        return {"cloud": dict(empty), "scan": dict(empty)}

    def clear(self, **_kwargs: Any) -> None:
        return None

    def on_lidar_scan(self, _cloud: Any) -> None:
        return None

    def on_map_observation(self, _frame: Any) -> None:
        return None

    def on_map_scene(self, _frame: Any) -> None:
        return None


def init_core_state(
    gw: Any,
    *,
    sse_raster_min_interval_s: float,
) -> None:
    gw._state_lock = threading.RLock()
    gw._runtime_cache = LocCache()
    gw._icp_quality = 0.0
    gw._localization_status = None
    gw._cached_slam_profile = ""
    gw._slam_profile_ts = 0.0
    gw._session_projection_key = None
    gw._session_mode = "idle"
    gw._session_product = gw._compiled_product or None
    gw._session_map = None
    gw._session_slam_profile = "stopped"
    gw._session_since = time.time()
    gw._mode_controller = None
    gw._sg_json = "{}"
    gw._navigation_state = None
    gw._navigation_goal_status_by_task = OrderedDict()
    gw._navigation_goal_status_by_request = OrderedDict()
    gw._navigation_goal_status_sequences = {}
    gw._latest_navigation_goal_status = None
    # Process-local link from native task facts back to the conversation run
    # that admitted the task.  Native execution remains authoritative.
    gw._agent_task_bindings = {}
    gw._agent_request_bindings = {}
    gw._inspection_task_timeline = create_inspection_task_timeline()
    gw._mode = "manual"
    gw._last_path = []
    gw._last_local_path = []
    gw._last_path_meta = None
    gw._last_local_path_meta = None

    gw._lease = ControlLease()
    gw._command_journal = CommandJournal()

    gw._sse_lock = threading.Lock()
    gw._sse_queues: list[asyncio.Queue] = []
    gw._sse_queue_loops: dict[asyncio.Queue, asyncio.AbstractEventLoop | None] = {}
    gw._sse_queue_event_types: dict[asyncio.Queue, set[str] | None] = {}
    gw._sse_queue_elevation_payload: dict[asyncio.Queue, bool] = {}
    gw._sse_reliable_seq: dict[asyncio.Queue, int] = {}
    gw._sse_queue_maxsize = DEFAULT_SSE_QUEUE_MAXSIZE
    gw._sse_event_seq = 0
    gw._sse_published_events = 0
    gw._sse_dropped_events = 0
    gw._sse_max_depth_seen = 0
    gw._sse_raster_min_interval_s = sse_raster_min_interval_s
    gw._sse_raster_last_emit = {}
    gw._sse_suppressed_events = {}
    gw._latest_elevation_event: dict[str, Any] | None = None


def init_module_refs(gw: Any) -> None:
    gw._all_modules = {}
    gw._goals = None
    gw._nav_commands = None
    gw._inspection = None
    gw._sensor_control_module = None
    gw.localization = Localization()


def init_recording_state(gw: Any) -> None:
    gw._recording = NativeRecordingService()
    from gateway.services.imu_monitor import ImuMonitor
    from gateway.services.runtime_status import robot_model

    gw._imu_monitor = ImuMonitor(getattr(gw, "_observations", None), gw._recording._root() / "imu", robot_model(gw))


def init_cloud_and_frame_state(gw: Any, *, frame_tree: Any | None) -> None:
    gw._cloud_viewer = _NullCloudViewer()
    gw._blackbox = _NullBlackBox()
    gw._frame_tree = frame_tree or FrameTree.from_robot_config()


def init_runtime_status_state(
    gw: Any,
    *,
    brainstem_health_cache_ttl_s: float,
) -> None:
    gw._temporal_store = None
    gw._sg_throttle = 0
    gw._slam_status_throttle = 0

    gw._brainstem_health_lock = threading.Lock()
    gw._brainstem_health_cache = None
    gw._brainstem_health_cache_ts = 0.0
    gw._brainstem_health_refreshing = False
    gw._brainstem_health_refresh_thread = None
    gw._brainstem_health_cache_ttl_s = brainstem_health_cache_ttl_s


def init_drift_watchdog_state(
    gw: Any,
    *,
    enabled: bool,
    interval_s: float,
    v_limit: float,
    cooldown_s: float,
) -> None:
    gw._drift_watchdog_enabled = enabled
    gw._drift_watchdog_interval = interval_s
    gw._drift_watchdog_v_limit = v_limit
    gw._drift_watchdog_cooldown = cooldown_s
    gw._drift_last_report_ts = 0.0
    gw._drift_incident_count = 0
    gw._drift_watchdog_thread = None


def init_exploration_state(gw: Any) -> None:
    gw._exploring = False
    gw._explore_runs = None
    gw._explore_projection_stop_requests = set()
    gw._tagged_loc_module = None


def init_server_state(gw: Any) -> None:
    gw._app = None
    gw._server = None
    gw._grpc_server = None
    gw._server_error = None
    gw._server_thread = None
    gw._stop_event = threading.Event()
    gw._defer_server = False
    gw._runtime_status_provider = None
    gw._system_handle = None
    gw._ws_registry = None
