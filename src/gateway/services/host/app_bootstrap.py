"""Lightweight App/Web bootstrap contract for GatewayModule."""

from __future__ import annotations

import math
import os
import threading
import time
from collections.abc import Mapping
from typing import Any

from gateway.maps.transport import map_management_available
from gateway.navigation.status import build_navigation_status
from gateway.services.telemetry.media_status import build_media_status
from gateway.services.runtime.runtime_status import build_localization_status_from_parts, robot_model, runtime_identity
from gateway.services.runtime.runtime_status import (
    safe_session as _safe_session,
)
from gateway.services.runtime.safety_status import (
    safety_summary,
)
from gateway.services.viewer.traffic import (
    DEFAULT_SSE_RASTER_MIN_INTERVAL_S,
    SSE_DIAGNOSTIC_EVENT_TYPES,
    SSE_EVENT_SCHEMA_VERSION,
    SSE_EVENT_TYPES,
    SSE_RETRY_MS,
)
from gateway.services.viewer.traffic import (
    snapshot as traffic_snapshot,
)

APP_BOOTSTRAP_SCHEMA_VERSION = 4
APP_CAPABILITIES_SCHEMA_VERSION = 2
APP_TRAFFIC_SCHEMA_VERSION = 1
_TELEMETRY_ONLINE_MAX_AGE_S = 5.0
_OPERATION_CONTRACT_CACHE_ATTR = "_app_capabilities_operation_contract_cache"
_OPERATION_CONTRACT_CACHE_LOCK = threading.RLock()

CLIENT_LINKS: dict[str, str] = {
    "robot_capabilities": "/api/v1/robot/capabilities",
    "robot_sensor": "/api/v1/robot/sensors/{sensor}",
    "bootstrap": "/api/v1/app/bootstrap",
    "capabilities": "/api/v1/app/capabilities",
    "traffic": "/api/v1/app/traffic",
    "state": "/api/v1/state",
    "scene_graph": "/api/v1/scene_graph",
    "locations": "/api/v1/locations",
    "location_detail": "/api/v1/locations/{name}",
    "path": "/api/v1/path",
    "localization_status": "/api/v1/localization/status",
    "navigation_status": "/api/v1/navigation/status",
    "navigation_goal_status": "/api/v1/navigation/goals/{request_id}",
    "navigation_task_status": "/api/v1/navigation/tasks/{task_id}",
    "runtime_dataflow": "/api/v1/runtime/dataflow",
    "runtime_dataflow_topic": "/api/v1/runtime/dataflow/topic",
    "runtime_dataflow_subscribe": "/api/v1/runtime/dataflow/subscribe",
    "health": "/api/v1/health",
    "metrics": "/api/v1/metrics",
    "readiness": "/api/v1/readiness",
    "session": "/api/v1/session",
    "events": "/api/v1/events",
    "events_ws": "/ws/events",
    "teleop_ws": "/ws/teleop",
    "camera_ws": "/ws/camera",
    "cloud_ws": "/ws/cloud",
    "scan_ws": "/ws/scan",
    "camera_snapshot": "/api/v1/camera/snapshot",
    "webrtc_whep": "/api/v1/webrtc/whep",
    "webrtc_status": "/api/v1/webrtc/status",
    "goal": "/api/v1/goal",
    "navigate_click": "/api/v1/navigate/click",
    "navigation_goal_candidate": "/api/v1/navigation/goal_candidate",
    "navigation_plan": "/api/v1/navigation/plan",
    "inspection_acceptance": "/api/v1/inspection/acceptance",
    "inspection_routes": "/api/v1/inspection/routes",
    "inspection_route_detail": "/api/v1/inspection/routes/{route_id}",
    "inspection_tasks": "/api/v1/inspection/tasks",
    "inspection_task_status": "/api/v1/inspection/tasks/{task_id}",
    "inspection_task_report": "/api/v1/inspection/tasks/{task_id}/report",
    "inspection_task_pause": "/api/v1/inspection/tasks/{task_id}/pause",
    "inspection_task_resume": "/api/v1/inspection/tasks/{task_id}/resume",
    "inspection_task_cancel": "/api/v1/inspection/tasks/{task_id}/cancel",
    "inspection_status": "/api/v1/inspection/status",
    "inspection_schedules": "/api/v1/inspection/schedules",
    "inspection_schedule_detail": "/api/v1/inspection/schedules/{schedule_id}",
    "navigation_cancel": "/api/v1/navigation/cancel",
    "navigation_task_cancel": "/api/v1/navigation/tasks/{task_id}/cancel",
    "navigation_task_pause": "/api/v1/navigation/tasks/{task_id}/pause",
    "navigation_task_resume": "/api/v1/navigation/tasks/{task_id}/resume",
    "navigation_resume": "/api/v1/navigation/resume",
    "stop": "/api/v1/stop",
    "estop_reset": "/api/v1/estop/reset",
    "instruction": "/api/v1/instruction",
    "visual_servo": "/api/v1/visual_servo",
    "follow_stop_active": "/api/v1/follow/stop_active",
    "mode": "/api/v1/mode",
    "lease": "/api/v1/lease",
    "maps": "/api/v1/slam/maps",
    "map_delete": "/api/v1/maps/{name}",
    "map_build_occupancy": "/api/v1/maps/{name}/build_occupancy",
    "map_rename": "/api/v1/map/rename",
    "map_save": "/api/v1/map/save",
    "map_operations": "/api/v1/maps/operations",
    "map_operation_status": "/api/v1/maps/operations/{operation_id}",
    "map_operation_cancel": "/api/v1/maps/operations/{operation_id}/cancel",
    "map_operation_retry": "/api/v1/maps/operations/{operation_id}/retry",
    "map_operation_process": "/api/v1/maps/operations/{operation_id}/process",
    "map_operation_reoptimize": "/api/v1/maps/operations/{operation_id}/reoptimize",
    "map_operation_source": "/api/v1/maps/operations/{operation_id}/source/pcd",
    "map_import_pcd": "/api/v1/maps/import_pcd",
    "map_crop": "/api/v1/maps/{name}/crop",
    "map_edit_preview": "/api/v1/maps/{name}/edit_preview",
    "map_no_go": "/api/v1/maps/{name}/no_go",
    "map_surface": "/api/v1/maps/{name}/surface",
    "map_no_go_region": "/api/v1/maps/{name}/no_go/{region_id}",
    "map_mark_zone": "/api/v1/maps/{name}/mark_zone",
    "map_build_octomap": "/api/v1/maps/{name}/build_octomap",
    "map_validate_plan": "/api/v1/maps/{name}/validate_plan",
    "map_cloud_reset": "/api/v1/map_cloud/reset",
    "map_points": "/api/v1/map/points",
    "saved_map_points": "/api/v1/maps/{name}/points",
    "map_minimap": "/api/v1/maps/{name}/minimap",
    "explore_status": "/api/v1/explore/status",
    "explore_start": "/api/v1/explore/start",
    "explore_stop": "/api/v1/explore/stop",
    "explore_directed": "/api/v1/explore/directed",
    "explore_directed_clear": "/api/v1/explore/directed/clear",
    "service_status": "/api/v1/services/status",
    "slam_status": "/api/v1/slam/status",
    "localization_relocalize": "/api/v1/localization/relocalizations",
    "localization_map_tracking": "/api/v1/localization/map-tracking",
    "recording_start": "/api/v1/recordings/start",
    "recording_stop": "/api/v1/recordings/stop",
    "recording_status": "/api/v1/recordings/status",
    "memory_temporal": "/api/v1/memory/temporal",
    "memory_temporal_semantic": "/api/v1/memory/temporal/semantic",
    "diagnostic_pack": "/api/v1/diagnostic_pack",
    "field_check": "/api/v1/diagnostics/field-check",
    "routecheck_latest": "/api/v1/diagnostics/routecheck/latest",
    "real_runtime_evidence_latest": "/api/v1/diagnostics/real-runtime-evidence/latest",
    "runtime_contract": "/api/v1/diagnostics/runtime-contract",
}

CLIENT_ENDPOINTS: dict[str, dict[str, dict[str, str]]] = {
    "app": {
        "bootstrap": {"method": "GET", "path": CLIENT_LINKS["bootstrap"]},
        "robot_capabilities": {"method": "GET", "path": CLIENT_LINKS["robot_capabilities"]},
        "robot_sensor": {"method": "GET", "path": CLIENT_LINKS["robot_sensor"]},
        "capabilities": {"method": "GET", "path": CLIENT_LINKS["capabilities"]},
        "traffic": {"method": "GET", "path": CLIENT_LINKS["traffic"]},
    },
    "state": {
        "snapshot": {"method": "GET", "path": CLIENT_LINKS["state"]},
        "scene_graph": {"method": "GET", "path": CLIENT_LINKS["scene_graph"]},
        "locations": {"method": "GET", "path": CLIENT_LINKS["locations"]},
        "location_create": {"method": "POST", "path": CLIENT_LINKS["locations"]},
        "location_update": {"method": "PUT", "path": CLIENT_LINKS["location_detail"]},
        "location_delete": {"method": "DELETE", "path": CLIENT_LINKS["location_detail"]},
        "path": {"method": "GET", "path": CLIENT_LINKS["path"]},
        "localization_status": {
            "method": "GET",
            "path": CLIENT_LINKS["localization_status"],
        },
        "navigation_status": {
            "method": "GET",
            "path": CLIENT_LINKS["navigation_status"],
        },
        "runtime_dataflow": {
            "method": "GET",
            "path": CLIENT_LINKS["runtime_dataflow"],
        },
        "runtime_dataflow_topic": {
            "method": "GET",
            "path": CLIENT_LINKS["runtime_dataflow_topic"],
        },
        "runtime_dataflow_subscribe": {
            "method": "POST",
            "path": CLIENT_LINKS["runtime_dataflow_subscribe"],
        },
        "health": {"method": "GET", "path": CLIENT_LINKS["health"]},
        "metrics": {"method": "GET", "path": CLIENT_LINKS["metrics"]},
        "readiness": {"method": "GET", "path": CLIENT_LINKS["readiness"]},
    },
    "realtime": {
        "events": {"method": "SSE", "path": CLIENT_LINKS["events"]},
        "events_ws": {"method": "WS", "path": CLIENT_LINKS["events_ws"]},
        "teleop": {"method": "WS", "path": CLIENT_LINKS["teleop_ws"]},
        "camera": {"method": "WS", "path": CLIENT_LINKS["camera_ws"]},
        "cloud": {"method": "WS", "path": CLIENT_LINKS["cloud_ws"]},
        "scan": {"method": "WS", "path": CLIENT_LINKS["scan_ws"]},
    },
    "control": {
        "navigation_goal_candidate": {
            "method": "POST",
            "path": CLIENT_LINKS["navigation_goal_candidate"],
        },
        "navigation_plan": {"method": "POST", "path": CLIENT_LINKS["navigation_plan"]},
        "navigation_cancel": {"method": "POST", "path": CLIENT_LINKS["navigation_cancel"]},
        "navigation_task_cancel": {"method": "POST", "path": CLIENT_LINKS["navigation_task_cancel"]},
        "navigation_task_pause": {"method": "POST", "path": CLIENT_LINKS["navigation_task_pause"]},
        "navigation_task_resume": {"method": "POST", "path": CLIENT_LINKS["navigation_task_resume"]},
        "navigation_resume": {"method": "POST", "path": CLIENT_LINKS["navigation_resume"]},
        "goal": {"method": "POST", "path": CLIENT_LINKS["goal"]},
        "navigate_click": {"method": "POST", "path": CLIENT_LINKS["navigate_click"]},
        "stop": {"method": "POST", "path": CLIENT_LINKS["stop"]},
        "instruction": {"method": "POST", "path": CLIENT_LINKS["instruction"]},
        "visual_servo": {"method": "POST", "path": CLIENT_LINKS["visual_servo"]},
        "follow_stop_active": {"method": "POST", "path": CLIENT_LINKS["follow_stop_active"]},
        "mode": {"method": "POST", "path": CLIENT_LINKS["mode"]},
        "lease": {"method": "POST", "path": CLIENT_LINKS["lease"]},
    },
    "media": {
        "camera_snapshot": {"method": "GET", "path": CLIENT_LINKS["camera_snapshot"]},
        "webrtc_whep": {"method": "POST", "path": CLIENT_LINKS["webrtc_whep"]},
        "webrtc_status": {"method": "GET", "path": CLIENT_LINKS["webrtc_status"]},
    },
    "map": {
        "maps": {"method": "GET", "path": CLIENT_LINKS["maps"]},
        "map_delete": {"method": "DELETE", "path": CLIENT_LINKS["map_delete"]},
        "map_build_occupancy": {
            "method": "POST",
            "path": CLIENT_LINKS["map_build_occupancy"],
        },
        "map_rename": {"method": "POST", "path": CLIENT_LINKS["map_rename"]},
        "map_save": {"method": "POST", "path": CLIENT_LINKS["map_save"]},
        "map_operations": {
            "method": "GET",
            "path": CLIENT_LINKS["map_operations"],
        },
        "map_operation_status": {
            "method": "GET",
            "path": CLIENT_LINKS["map_operation_status"],
        },
        "map_operation_cancel": {
            "method": "POST",
            "path": CLIENT_LINKS["map_operation_cancel"],
        },
        "map_operation_retry": {
            "method": "POST",
            "path": CLIENT_LINKS["map_operation_retry"],
        },
        "map_operation_process": {"method": "POST", "path": CLIENT_LINKS["map_operation_process"]},
        "map_operation_reoptimize": {"method": "POST", "path": CLIENT_LINKS["map_operation_reoptimize"]},
        "map_operation_source": {"method": "GET", "path": CLIENT_LINKS["map_operation_source"]},
        "map_import_pcd": {"method": "POST", "path": CLIENT_LINKS["map_import_pcd"]},
        "map_crop": {"method": "POST", "path": CLIENT_LINKS["map_crop"]},
        "map_edit_preview": {"method": "POST", "path": CLIENT_LINKS["map_edit_preview"]},
        "map_no_go": {"method": "GET", "path": CLIENT_LINKS["map_no_go"]},
        "map_surface": {"method": "GET", "path": CLIENT_LINKS["map_surface"]},
        "map_no_go_set": {"method": "PUT", "path": CLIENT_LINKS["map_no_go"]},
        "map_no_go_delete": {"method": "DELETE", "path": CLIENT_LINKS["map_no_go_region"]},
        "map_mark_zone": {"method": "POST", "path": CLIENT_LINKS["map_mark_zone"]},
        "map_build_octomap": {
            "method": "POST",
            "path": CLIENT_LINKS["map_build_octomap"],
        },
        "map_validate_plan": {
            "method": "POST",
            "path": CLIENT_LINKS["map_validate_plan"],
        },
        "map_cloud_reset": {"method": "POST", "path": CLIENT_LINKS["map_cloud_reset"]},
        "map_points": {"method": "GET", "path": CLIENT_LINKS["map_points"]},
        "saved_map_points": {"method": "GET", "path": CLIENT_LINKS["saved_map_points"]},
        "map_minimap": {"method": "GET", "path": CLIENT_LINKS["map_minimap"]},
        "session": {"method": "GET", "path": CLIENT_LINKS["session"]},
        "explore_status": {"method": "GET", "path": CLIENT_LINKS["explore_status"]},
        "explore_start": {"method": "POST", "path": CLIENT_LINKS["explore_start"]},
        "explore_stop": {"method": "POST", "path": CLIENT_LINKS["explore_stop"]},
        "explore_directed": {"method": "POST", "path": CLIENT_LINKS["explore_directed"]},
        "explore_directed_clear": {
            "method": "POST",
            "path": CLIENT_LINKS["explore_directed_clear"],
        },
    },
    "localization": {
        "relocalize": {
            "method": "POST",
            "path": CLIENT_LINKS["localization_relocalize"],
        },
        "map_tracking": {
            "method": "POST",
            "path": CLIENT_LINKS["localization_map_tracking"],
        },
    },
    "ops": {
        "service_status": {"method": "GET", "path": CLIENT_LINKS["service_status"]},
        "slam_status": {"method": "GET", "path": CLIENT_LINKS["slam_status"]},
        "recording_start": {"method": "POST", "path": CLIENT_LINKS["recording_start"]},
        "recording_stop": {"method": "POST", "path": CLIENT_LINKS["recording_stop"]},
        "recording_status": {"method": "GET", "path": CLIENT_LINKS["recording_status"]},
        "memory_temporal": {"method": "GET", "path": CLIENT_LINKS["memory_temporal"]},
        "memory_temporal_semantic": {"method": "POST", "path": CLIENT_LINKS["memory_temporal_semantic"]},
        "diagnostic_pack": {"method": "GET", "path": CLIENT_LINKS["diagnostic_pack"]},
        "field_check": {
            "method": "POST",
            "path": CLIENT_LINKS["field_check"],
        },
        "inspection_acceptance": {
            "method": "POST",
            "path": CLIENT_LINKS["inspection_acceptance"],
        },
        "inspection_routes": {"method": "GET", "path": CLIENT_LINKS["inspection_routes"]},
        "inspection_route_create": {
            "method": "POST",
            "path": CLIENT_LINKS["inspection_routes"],
        },
        "inspection_route_detail": {
            "method": "GET",
            "path": CLIENT_LINKS["inspection_route_detail"],
        },
        "inspection_route_delete": {
            "method": "DELETE",
            "path": CLIENT_LINKS["inspection_route_detail"],
        },
        "inspection_task_list": {
            "method": "GET",
            "path": CLIENT_LINKS["inspection_tasks"],
        },
        "inspection_task_start": {
            "method": "POST",
            "path": CLIENT_LINKS["inspection_tasks"],
        },
        "inspection_task_status": {
            "method": "GET",
            "path": CLIENT_LINKS["inspection_task_status"],
        },
        "inspection_task_report": {
            "method": "GET",
            "path": CLIENT_LINKS["inspection_task_report"],
        },
        "inspection_task_pause": {
            "method": "POST",
            "path": CLIENT_LINKS["inspection_task_pause"],
        },
        "inspection_task_resume": {
            "method": "POST",
            "path": CLIENT_LINKS["inspection_task_resume"],
        },
        "inspection_task_cancel": {
            "method": "POST",
            "path": CLIENT_LINKS["inspection_task_cancel"],
        },
        "inspection_status": {"method": "GET", "path": CLIENT_LINKS["inspection_status"]},
        "inspection_schedule_list": {"method": "GET", "path": CLIENT_LINKS["inspection_schedules"]},
        "inspection_schedule_create": {"method": "POST", "path": CLIENT_LINKS["inspection_schedules"]},
        "inspection_schedule_update": {"method": "PUT", "path": CLIENT_LINKS["inspection_schedule_detail"]},
        "inspection_schedule_delete": {"method": "DELETE", "path": CLIENT_LINKS["inspection_schedule_detail"]},
        "routecheck_latest": {"method": "GET", "path": CLIENT_LINKS["routecheck_latest"]},
        "real_runtime_evidence_latest": {
            "method": "GET",
            "path": CLIENT_LINKS["real_runtime_evidence_latest"],
        },
        "runtime_contract": {"method": "GET", "path": CLIENT_LINKS["runtime_contract"]},
    },
}

PROBE_ENDPOINTS: dict[str, dict[str, str]] = {
    "liveness": {"method": "GET", "path": "/health"},
    "readiness": {"method": "GET", "path": "/ready"},
}


def _mapping(value: Any) -> dict[str, Any]:
    if isinstance(value, Mapping):
        return dict(value)
    return {}


def _map_summary(gw: Any, session: Mapping[str, Any]) -> dict[str, Any]:
    cloud_summary = gw._cloud_viewer.map_summary()
    live_points = _int_value(cloud_summary.get("live_points"), 0)
    return {
        "active": session.get("active_map"),
        "has_live_cloud": live_points > 0,
        "live_points": live_points,
        "live_cloud_frames": _int_value(cloud_summary.get("live_cloud_frames"), 0),
        "has_manager": False,
        "map_has_pcd": bool(session.get("map_has_pcd", False)),
        "map_has_octomap": bool(session.get("map_has_octomap", False)),
    }


def _traffic_summary(gw: Any) -> dict[str, Any]:
    try:
        snapshot = traffic_snapshot(gw)
        if isinstance(snapshot, Mapping):
            return dict(snapshot)
    except (AttributeError, TypeError):
        pass
    return {
        "sse": {
            "clients": 0,
            "queue_maxsize": None,
            "drop_policy": "drop_oldest",
        },
        "cloud": {
            "clients": 0,
            "queue_maxsize": None,
            "drop_policy": "drop_oldest",
        },
        "recommended_client_rates_hz": {},
    }


def _int_value(value: Any, default: int = 0) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def _max_depth(stats: Mapping[str, Any]) -> int:
    depths = stats.get("queue_depths", [])
    if isinstance(depths, list):
        candidates = [_int_value(item) for item in depths]
    else:
        candidates = []
    candidates.append(_int_value(stats.get("max_depth_seen")))
    return max(candidates, default=0)


def _traffic_warnings(traffic: Mapping[str, Any]) -> list[str]:
    warnings: list[str] = []
    sse = _mapping(traffic.get("sse"))
    cloud = _mapping(traffic.get("cloud"))

    if _int_value(sse.get("dropped_events")) > 0:
        warnings.append("sse_events_dropped")
    sse_maxsize = _int_value(sse.get("queue_maxsize"))
    if sse_maxsize > 0 and _max_depth(sse) >= max(1, int(sse_maxsize * 0.75)):
        warnings.append("sse_queue_pressure")

    if _int_value(cloud.get("dropped_frames")) > 0:
        warnings.append("cloud_frames_dropped_latest_only")
    cloud_maxsize = _int_value(cloud.get("queue_maxsize"))
    if cloud_maxsize > 0 and _max_depth(cloud) >= cloud_maxsize:
        warnings.append("cloud_queue_pressure")

    return warnings


def _large_event_policy(gw: Any) -> dict[str, Any]:
    return {
        "raster_min_interval_s": float(getattr(gw, "_sse_raster_min_interval_s", DEFAULT_SSE_RASTER_MIN_INTERVAL_S)),
        "elevation_payload": "opt_in_include_elevation=1",
        "native_traversability_payload": "bounded_latest_sse",
        "point_cloud_payload": "binary_websocket",
        "binary_cloud_endpoint": CLIENT_LINKS["cloud_ws"],
    }


def _scene_layer_contract(gw: Any) -> dict[str, Any]:
    return {
        "schema_version": 1,
        "coordinate_frame": "map",
        "coordinate_mapping": "lingtu_xyz_to_three_x_z_neg_y",
        "layers": [
            {
                "id": "saved_map",
                "kind": "point_cloud",
                "source": "saved_map_points",
                "transport": "http",
                "endpoint": CLIENT_LINKS["saved_map_points"],
                "role": "static_reference",
            },
            {
                "id": "live_cloud",
                "kind": "point_cloud",
                "source": "map_scene",
                "transport": "websocket",
                "endpoint": CLIENT_LINKS["cloud_ws"],
                "role": "clean_live_map",
            },
            {
                "id": "elevation",
                "kind": "raster_texture",
                "source": "maps.elevation",
                "transport": "sse",
                "endpoint": CLIENT_LINKS["events"],
                "role": "lowest_observed_z_not_ground",
                "subscription": "include_elevation=1",
            },
            {
                "id": "native_traversability",
                "kind": "raster_texture",
                "source": "native_traversability",
                "transport": "sse",
                "endpoint": CLIENT_LINKS["events"],
                "role": "control_risk_read_only_projection",
                "value_semantics": "control_risk_0_100",
            },
            {
                "id": "path",
                "kind": "polyline",
                "source": "global_path/local_path",
                "transport": "sse",
                "endpoint": CLIENT_LINKS["events"],
                "role": "navigation_plan",
            },
            {
                "id": "robot",
                "kind": "pose_marker",
                "source": "odometry",
                "transport": "sse",
                "endpoint": CLIENT_LINKS["events"],
                "role": "robot_pose",
            },
        ],
    }


def _client_traffic_policy(
    gw: Any,
    traffic: Mapping[str, Any],
    *,
    usage: str,
) -> dict[str, Any]:
    return {
        "usage": usage,
        "poll_rates_hz": traffic.get("recommended_client_rates_hz", {}),
        "events_endpoint": CLIENT_LINKS["events"],
        "traffic_endpoint": CLIENT_LINKS["traffic"],
        "cloud_endpoint": CLIENT_LINKS["cloud_ws"],
        "large_event_policy": _large_event_policy(gw),
        "backpressure": {
            "sse": _mapping(traffic.get("sse")).get("drop_policy"),
            "cloud": _mapping(traffic.get("cloud")).get("drop_policy"),
        },
    }


def _command_policy(gw: Any) -> dict[str, Any]:
    try:
        snapshot = gw._command_stats_snapshot()
        if isinstance(snapshot, Mapping):
            return dict(snapshot)
    except (AttributeError, TypeError):
        pass
    return {
        "idempotency_supported": False,
        "request_id_field": "request_id",
        "client_id_field": "client_id",
        "rate_policy_hz": {},
        "rate_policy_enforcement": "unavailable",
    }


def _compact_routes(gw: Any) -> tuple[dict[str, set[str]], set[str]] | None:
    """Return registered (http_routes, ws_routes) when running in compact profile."""
    app = getattr(gw, "_app", None)
    state = getattr(app, "state", None)
    if getattr(state, "gateway_profile", None) != "compact":
        return None
    routes = getattr(app, "routes", None)
    if not routes:
        return None
    http_routes: dict[str, set[str]] = {}
    ws_routes: set[str] = set()
    for route in routes:
        path = str(getattr(route, "path_format", None) or getattr(route, "path", "") or "")
        if not path:
            continue
        methods = getattr(route, "methods", None)
        if methods:
            http_routes.setdefault(path, set()).update(str(method).upper() for method in methods)
        elif path.startswith("/ws/"):
            ws_routes.add(path)
    return http_routes, ws_routes


def client_links(gw: Any) -> dict[str, str]:
    """Return client links filtered to routes mounted in the active profile."""
    registered = _compact_routes(gw)
    if registered is None:
        return dict(CLIENT_LINKS)
    http_routes, ws_routes = registered
    return {
        name: path
        for name, path in CLIENT_LINKS.items()
        if path in http_routes or path in ws_routes
    }


def _filter_endpoint_groups(
    gw: Any,
    groups: Mapping[str, Mapping[str, Mapping[str, str]]],
) -> Mapping[str, Mapping[str, Mapping[str, str]]]:
    registered = _compact_routes(gw)
    if registered is None:
        return groups
    http_routes, ws_routes = registered
    filtered: dict[str, dict[str, Mapping[str, str]]] = {}
    for group, endpoints in groups.items():
        kept: dict[str, Mapping[str, str]] = {}
        for name, spec in endpoints.items():
            method = str(spec.get("method", "")).upper()
            path = str(spec.get("path", "")).split("?", 1)[0]
            if method == "WS":
                if path in ws_routes:
                    kept[name] = spec
            else:
                lookup_method = "GET" if method == "SSE" else method
                if lookup_method in http_routes.get(path, ()):
                    kept[name] = spec
        filtered[group] = kept
    return filtered


def _feature_flags(gw: Any) -> dict[str, bool]:
    explorer_available = bool(gw._explorer_available())
    registered = _compact_routes(gw)
    runtime_dataflow = (
        CLIENT_LINKS["runtime_dataflow"] in registered[0]
        if registered is not None
        else True
    )
    return {
        "state": True,
        "health": True,
        "mapping": True,
        "map_management": map_management_available(gw),
        "localization": True,
        "navigation": True,
        "runtime_dataflow": runtime_dataflow,
        "exploration": explorer_available,
        "teleop": True,
        "camera_snapshot": True,
        "whep": True,
        "scene_graph": True,
        "locations": True,
        "sessions": True,
    }


def _active_env_backend(gw: Any, env: str) -> str | None:
    if env != "sim":
        return None
    plan = getattr(gw, "_compiled_run_plan", None)
    simulation = getattr(plan, "simulation", None)
    if not isinstance(simulation, Mapping):
        return None
    session = simulation.get("session")
    if not isinstance(session, Mapping):
        return None
    runtime = session.get("runtime")
    if not isinstance(runtime, Mapping):
        return None
    backend = runtime.get("backend")
    if isinstance(backend, str) and backend and backend == backend.strip():
        return backend
    return None


def _runtime_product_capabilities(gw: Any) -> dict[str, Any]:
    """Return Product availability from the resolved Env/RunPlan source."""

    from lingtu.assembly.graph.loader import load_runtime_graph, product_variant_names

    identity = runtime_identity(gw)
    env = str(identity["env"])
    backend = _active_env_backend(gw, env)
    run_plan_available = getattr(gw, "_compiled_run_plan", None) is not None
    graph = getattr(gw, "_runtime_product_graph", None)
    if graph is None:
        # Product declarations belong to this Host; live identity stays per request.
        graph = load_runtime_graph()
        gw._runtime_product_graph = graph
    env_spec = graph.envs.get(env, {})
    availability_source = "env"
    implementation = env_spec
    backend_error: str | None = None
    if env == "sim":
        implementation = {}
        availability_source = "env_backend"
        backends = env_spec.get("backends")
        if not backend:
            backend_error = "sim backend is not resolved by the active RunPlan"
        elif isinstance(backends, Mapping):
            candidate = backends.get(backend)
            if isinstance(candidate, Mapping):
                implementation = candidate
            else:
                backend_error = (
                    f"sim backend '{backend}' is not declared by the active Runtime Graph"
                )
        else:
            backend_error = "sim backends are not declared by the active Runtime Graph"

    supported = implementation.get("supported_products")
    supported_products = {
        str(item)
        for item in supported
        if isinstance(item, str)
    } if isinstance(supported, (list, tuple)) else set()
    variant_limits = implementation.get("supported_product_variants")
    if not isinstance(variant_limits, Mapping):
        variant_limits = {}

    products: dict[str, dict[str, Any]] = {}
    for product, product_spec in sorted(graph.products.items()):
        if product_spec.get("operator_switchable") is not True:
            continue
        declared_variants = list(product_variant_names(product_spec))
        allowed_variants = variant_limits.get(product)
        if isinstance(allowed_variants, (list, tuple)):
            variants = [str(item) for item in allowed_variants if isinstance(item, str)]
        else:
            variants = declared_variants
        available = (
            run_plan_available
            and backend_error is None
            and product in supported_products
        )
        reason = None
        if not available:
            if not run_plan_available:
                reason = "active RunPlan is unavailable"
            elif backend_error is not None:
                reason = backend_error
            elif env == "sim" and backend:
                reason = f"Env 'sim' backend '{backend}' does not support Product '{product}'"
            else:
                reason = f"Env '{env}' does not support Product '{product}'"
        products[product] = {
            "product": product,
            "available": available,
            "reason": reason,
            "variants": variants,
        }

    return {
        "env": env,
        "product": identity.get("product"),
        "state": identity["state"],
        "product_session_id": identity.get("product_session_id"),
        "backend": backend,
        "availability_source": availability_source,
        "products": products,
    }


def _whep_summary() -> dict[str, Any]:
    return {
        "supported": True,
        "endpoint": CLIENT_LINKS["webrtc_whep"],
        "status": CLIENT_LINKS["webrtc_status"],
    }


def _media_summary(gw: Any) -> dict[str, Any]:
    media = build_media_status(gw)
    return {
        "events": CLIENT_LINKS["events"],
        "events_ws": CLIENT_LINKS["events_ws"],
        "teleop_ws": CLIENT_LINKS["teleop_ws"],
        "camera_ws": CLIENT_LINKS["camera_ws"],
        "cloud_ws": CLIENT_LINKS["cloud_ws"],
        "scan_ws": CLIENT_LINKS["scan_ws"],
        "camera_snapshot": CLIENT_LINKS["camera_snapshot"],
        "webrtc_whep": CLIENT_LINKS["webrtc_whep"],
        "webrtc_status": CLIENT_LINKS["webrtc_status"],
        "camera": media["camera"],
        "whep": _whep_summary(),
    }


def _schema_name(schema: Any) -> str | None:
    raw = _mapping(schema)
    ref = raw.get("$ref")
    if isinstance(ref, str):
        return ref.rsplit("/", 1)[-1]
    for key in ("anyOf", "oneOf"):
        variants = raw.get(key)
        if isinstance(variants, list):
            names = [_schema_name(item) for item in variants]
            joined = "|".join(name for name in names if name)
            if joined:
                return joined
    if raw.get("type") == "object":
        title = raw.get("title")
        if isinstance(title, str) and title:
            return title
    typ = raw.get("type")
    return str(typ) if typ else None


def _openapi_route_signature(app: Any) -> tuple[tuple[str, tuple[str, ...]], ...]:
    routes = getattr(app, "routes", [])
    signature: list[tuple[str, tuple[str, ...]]] = []
    for route in routes:
        path = getattr(route, "path", None)
        if not path:
            continue
        methods = getattr(route, "methods", None) or []
        signature.append(
            (
                str(path),
                tuple(sorted(str(method).upper() for method in methods)),
            )
        )
    return tuple(signature)


def _schema_name_from_type(tp: Any) -> str | None:
    if tp is None:
        return None
    if tp is type(None):
        return "null"
    origin = getattr(tp, "__origin__", None)
    args = getattr(tp, "__args__", None)
    if origin is not None and args and (str(origin) == "typing.Union" or getattr(origin, "__name__", "") == "UnionType"):
        names = [_schema_name_from_type(arg) for arg in args]
        joined = "|".join(name for name in names if name)
        return joined or None
    if type(tp).__name__ == "UnionType" and args:
        names = [_schema_name_from_type(arg) for arg in args]
        joined = "|".join(name for name in names if name)
        return joined or None
    if origin in (list, tuple, set, frozenset) or tp in (list, tuple, set, frozenset):
        return "array"
    if origin is dict or tp is dict:
        return "object"
    if hasattr(tp, "model_fields") or hasattr(tp, "__fields__"):
        name = getattr(tp, "__name__", None)
        return str(name) if name else None
    primitive = {
        str: "string",
        int: "integer",
        float: "number",
        bool: "boolean",
    }.get(tp)
    if primitive is not None:
        return primitive
    return None


def _contracts_from_fastapi_routes(app: Any) -> dict[tuple[str, str], dict[str, Any]] | None:
    """Extract operation contracts directly from FastAPI APIRoutes without building full OpenAPI JSON."""
    routes = getattr(app, "routes", None)
    if not routes:
        return None
    try:
        from fastapi.routing import APIRoute
    except ImportError:
        return None

    api_routes = [route for route in routes if isinstance(route, APIRoute)]
    if not api_routes:
        return None

    contracts: dict[tuple[str, str], dict[str, Any]] = {}
    for route in api_routes:
        if not getattr(route, "include_in_schema", True):
            continue
        path = str(getattr(route, "path_format", None) or getattr(route, "path", "") or "")
        if not path:
            continue
        extra_responses = getattr(route, "responses", None) or {}
        base_status = str(route.status_code if route.status_code is not None else 200)
        dependant = getattr(route, "dependant", None)
        has_validation = bool(
            getattr(route, "body_field", None) is not None
            or (
                dependant is not None
                and (
                    getattr(dependant, "query_params", None)
                    or getattr(dependant, "path_params", None)
                    or getattr(dependant, "header_params", None)
                    or getattr(dependant, "cookie_params", None)
                )
            )
        )
        req_schema: str | None = None
        body_field = getattr(route, "body_field", None)
        if body_field is not None:
            field_info = getattr(body_field, "field_info", None)
            tp = getattr(field_info, "annotation", None) or getattr(body_field, "type_", None)
            req_schema = _schema_name_from_type(tp)
            if req_schema == "object":
                field_name = getattr(body_field, "name", None)
                if isinstance(field_name, str) and field_name:
                    req_schema = field_name.replace("_", " ").title()

        for method in route.methods or ():
            http_method = str(method).upper()
            if http_method not in {"GET", "POST", "PUT", "PATCH", "DELETE"}:
                continue
            op_id = getattr(route, "operation_id", None) or getattr(route, "unique_id", None)
            status_codes = {base_status}
            for code in extra_responses:
                status_codes.add(str(code))
            if has_validation:
                status_codes.add("422")

            resp_content_types: set[str] = set()
            resp_schema: str | None = None
            if "200" in status_codes:
                r200 = extra_responses.get(200) or extra_responses.get("200") or {}
                if isinstance(r200, Mapping) and isinstance(r200.get("content"), Mapping):
                    resp_content_types.update(str(ct) for ct in r200["content"].keys())
                    media = r200["content"].get("application/json") or r200["content"].get("text/event-stream")
                    if isinstance(media, Mapping) and "schema" in media:
                        resp_schema = _schema_name(media.get("schema"))
                if base_status == "200":
                    rc = getattr(route.response_class, "value", route.response_class)
                    mt = getattr(rc, "media_type", None)
                    if mt:
                        resp_content_types.add(str(mt))
                if resp_schema is None and route.response_model is not None:
                    resp_schema = _schema_name_from_type(route.response_model)
                    if resp_schema == "object" and op_id:
                        resp_schema = f"Response {str(op_id).replace('_', ' ').title()}"
            contracts[(http_method, path)] = {
                "operation_id": op_id,
                "request_schema": req_schema,
                "response_schema": resp_schema,
                "response_content_types": sorted(resp_content_types),
                "status_codes": sorted(status_codes),
            }
    return contracts


def _operation_contracts(gw: Any) -> dict[tuple[str, str], dict[str, Any]]:
    app = getattr(gw, "_app", None)
    if app is None:
        return {}
    route_signature = _openapi_route_signature(app)
    with _OPERATION_CONTRACT_CACHE_LOCK:
        cached = getattr(gw, _OPERATION_CONTRACT_CACHE_ATTR, None)
        if (
            isinstance(cached, tuple)
            and len(cached) == 2
            and cached[0] == route_signature
            and isinstance(cached[1], dict)
        ):
            return cached[1]
        direct = _contracts_from_fastapi_routes(app)
        if direct is not None:
            setattr(gw, _OPERATION_CONTRACT_CACHE_ATTR, (route_signature, direct))
            return direct
        if not hasattr(app, "openapi"):
            return {}
        try:
            openapi = app.openapi()
        except Exception:
            return {}

        contracts: dict[tuple[str, str], dict[str, Any]] = {}
        for path, methods in _mapping(openapi.get("paths")).items():
            if not isinstance(methods, Mapping):
                continue
            for method, operation in methods.items():
                http_method = str(method).upper()
                if http_method not in {"GET", "POST", "PUT", "PATCH", "DELETE"}:
                    continue
                op = _mapping(operation)
                request_content = (
                    _mapping(op.get("requestBody")).get("content", {})
                    if isinstance(op.get("requestBody"), Mapping)
                    else {}
                )
                request_json = _mapping(_mapping(request_content).get("application/json"))
                responses = _mapping(op.get("responses"))
                response_200 = _mapping(responses.get("200"))
                response_content = _mapping(response_200.get("content"))
                response_json = _mapping(response_content.get("application/json"))
                response_schema = _schema_name(response_json.get("schema"))
                if response_schema is None:
                    response_media = _mapping(response_content.get("text/event-stream"))
                    response_schema = _schema_name(response_media.get("schema"))
                contracts[(http_method, str(path))] = {
                    "operation_id": op.get("operationId"),
                    "request_schema": _schema_name(request_json.get("schema")),
                    "response_schema": response_schema,
                    "response_content_types": sorted(response_content.keys()),
                    "status_codes": sorted(str(code) for code in responses.keys()),
                }
        setattr(gw, _OPERATION_CONTRACT_CACHE_ATTR, (route_signature, contracts))
        return contracts


def _enrich_endpoint_specs(
    gw: Any,
    groups: Mapping[str, Mapping[str, Mapping[str, str]]],
) -> dict[str, dict[str, dict[str, Any]]]:
    contracts = _operation_contracts(gw)
    enriched: dict[str, dict[str, dict[str, Any]]] = {}
    for group, endpoints in groups.items():
        enriched[group] = {}
        for name, spec in endpoints.items():
            item: dict[str, Any] = dict(spec)
            method = str(item.get("method", "")).upper()
            lookup_method = "GET" if method == "SSE" else method
            lookup_path = str(item.get("path", "")).split("?", 1)[0]
            contract = contracts.get((lookup_method, lookup_path))
            if contract:
                for key, value in contract.items():
                    if value in (None, []):
                        continue
                    item[key] = list(value) if isinstance(value, list) else value
            enriched[group][name] = item
    return enriched


def build_app_capabilities(gw: Any) -> dict[str, Any]:
    """Return stable client-facing API capabilities and traffic policies."""
    from diagnostics.field.gates import gate_catalog

    traffic = _traffic_summary(gw)
    now = time.time()
    endpoints = _filter_endpoint_groups(gw, CLIENT_ENDPOINTS)
    return {
        "schema_version": APP_CAPABILITIES_SCHEMA_VERSION,
        "ts": now,
        "server": {
            "api_version": "v1",
            "time": now,
        },
        "features": _feature_flags(gw),
        "runtime_products": _runtime_product_capabilities(gw),
        "endpoints": _enrich_endpoint_specs(gw, endpoints),
        "probes": _enrich_endpoint_specs(gw, {"probes": PROBE_ENDPOINTS})["probes"],
        "validation_gates": gate_catalog(),
        "realtime": {
            "events": {
                "path": CLIENT_LINKS["events"],
                "transport": "sse",
                "initial_snapshot": True,
                "heartbeat_s": 1.0,
                "schema_version": SSE_EVENT_SCHEMA_VERSION,
                "event_schema": "SSEEventEnvelope",
                "event_id_field": "event_id",
                "timestamp_field": "ts",
                "heartbeat_type": "ping",
                "snapshot_type": "snapshot",
                "event_types": list(SSE_EVENT_TYPES),
                "diagnostic_event_types": list(SSE_DIAGNOSTIC_EVENT_TYPES),
                "named_events": False,
                "browser_handler": "onmessage",
                "retry_ms": SSE_RETRY_MS,
                "replay_supported": False,
                "last_event_id_header": "Last-Event-ID",
                "drop_policy": traffic.get("sse", {}).get("drop_policy"),
                "large_event_policy": _large_event_policy(gw),
            },
            "events_ws": {
                "path": CLIENT_LINKS["events_ws"],
                "transport": "websocket",
                "initial_snapshot": True,
                "heartbeat_s": 15.0,
                "default_max_hz": 10.0,
                "max_hz_limit": 30.0,
                "supports_type_filter": True,
                "supports_dynamic_subscribe": True,
                "event_types": list(SSE_EVENT_TYPES),
            },
            "teleop": {
                "path": CLIENT_LINKS["teleop_ws"],
                "transport": "websocket",
                "control_messages": ["joy", "stop"],
                "binary_camera_frames": False,
            },
            "camera": {
                "path": CLIENT_LINKS["camera_ws"],
                "transport": "websocket",
                "binary_camera_frames": True,
                "explicit_subscription": True,
            },
            "cloud": {
                "path": CLIENT_LINKS["cloud_ws"],
                "transport": "websocket",
                "binary_point_cloud_frames": True,
                "semantic": "accumulated_mapping_cloud",
                "drop_policy": traffic.get("cloud", {}).get("drop_policy"),
            },
            "scan": {
                "path": CLIENT_LINKS["scan_ws"],
                "transport": "websocket",
                "binary_point_cloud_frames": True,
                "semantic": "current_lidar_scan",
                "drop_policy": traffic.get("scan", {}).get("drop_policy"),
            },
            "scene_layers": _scene_layer_contract(gw),
        },
        "client_policy": {
            "poll_rates_hz": traffic.get("recommended_client_rates_hz", {}),
            "commands": _command_policy(gw),
            "retry_safe_when_request_id_present": True,
        },
        "links": client_links(gw),
    }


def build_app_traffic(gw: Any) -> dict[str, Any]:
    """Return low-frequency App/Web traffic and realtime backpressure status."""
    now = time.time()
    traffic = _traffic_summary(gw)
    warnings = _traffic_warnings(traffic)
    return {
        "schema_version": APP_TRAFFIC_SCHEMA_VERSION,
        "ts": now,
        "server": {
            "api_version": "v1",
            "time": now,
        },
        "status": "degraded" if warnings else "ok",
        "sse": _mapping(traffic.get("sse")),
        "cloud": _mapping(traffic.get("cloud")),
        "scan": _mapping(traffic.get("scan")),
        "recommended_client_rates_hz": traffic.get("recommended_client_rates_hz", {}),
        "client_policy": _client_traffic_policy(
            gw,
            traffic,
            usage="low_frequency_monitoring",
        ),
        "warnings": warnings,
        "links": client_links(gw),
    }


def _ts_is_fresh(value: Any, now: float, max_age_s: float = _TELEMETRY_ONLINE_MAX_AGE_S) -> bool:
    if isinstance(value, bool):
        return False
    try:
        ts = float(value)
    except (TypeError, ValueError):
        return False
    return math.isfinite(ts) and -1.0 <= (now - ts) <= max_age_s


def _robot_online(
    gw: Any,
    *,
    now: float,
    odometry: Any,
    safety: Any,
    localization_status: Any,
    latest_robot_status: Any,
    odom_received_at: Any,
) -> bool:
    """Derive robot online state from fresh brainstem, driver, nav, or odometry telemetry."""
    if isinstance(latest_robot_status, Mapping) and _ts_is_fresh(latest_robot_status.get("ts"), now):
        return latest_robot_status.get("connected") is True

    now_mono = time.monotonic()
    driver_info: Mapping[str, Any] | None = None
    health_lock = getattr(gw, "_brainstem_health_lock", None)
    if health_lock is not None:
        with health_lock:
            cached = getattr(gw, "_brainstem_health_cache", None)
            cache_ts = getattr(gw, "_brainstem_health_cache_ts", 0.0)
    else:
        cached = getattr(gw, "_brainstem_health_cache", None)
        cache_ts = getattr(gw, "_brainstem_health_cache_ts", 0.0)
    if (
        isinstance(cached, Mapping)
        and isinstance(cache_ts, (int, float))
        and cache_ts > 0.0
        and (now_mono - float(cache_ts)) <= _TELEMETRY_ONLINE_MAX_AGE_S
        and cached.get("status") != "unavailable"
    ):
        driver_info = cached
    else:
        env = str(getattr(gw, "_compiled_env", "") or os.environ.get("LINGTU_ENV") or "").strip().lower()
        if env != "sim" or os.environ.get("LINGTU_DRIVER_STATUS_FILE", "").strip():
            from gateway.routes.health import _probe_brainstem_safely

            probed = _probe_brainstem_safely()
            if isinstance(probed, Mapping) and probed.get("status") != "unavailable":
                driver_info = probed

    if driver_info is not None:
        stale = driver_info.get("stale") is True
        status = str(driver_info.get("status") or "").strip().lower()
        if not stale and (driver_info.get("connected") is True or status in {"connected", "standby"}):
            return True
        if status in {"unreachable", "stale"}:
            return False

    avoid_bridge = getattr(gw, "_yunzhuo_avoid_bridge", None)
    snap_fn = getattr(avoid_bridge, "snapshot", None) if avoid_bridge is not None else None
    if callable(snap_fn):
        try:
            snap = snap_fn()
        except Exception:
            snap = None
        if isinstance(snap, Mapping) and snap.get("available") is True:
            updated = snap.get("updated_mono")
            if (
                isinstance(updated, (int, float))
                and updated > 0.0
                and (now_mono - float(updated)) <= _TELEMETRY_ONLINE_MAX_AGE_S
            ):
                return True

    from gateway.services.control.native_control import status_is_fresh as native_status_is_fresh
    from gateway.services.runtime.native_status import read_navigation_status

    if native_status_is_fresh(read_navigation_status(), now_s=now):
        return True

    if _ts_is_fresh(odom_received_at, now):
        return True
    for payload in (odometry, safety, localization_status):
        if isinstance(payload, Mapping) and _ts_is_fresh(payload.get("ts"), now):
            return True
    return False


def build_app_bootstrap(gw: Any) -> dict[str, Any]:
    """Return the first payload a mobile app or web client needs on connection."""
    now = time.time()
    model = robot_model(gw)
    with gw._state_lock:
        odometry = gw._odom
        safety = gw._navigation_state
        scene_graph_json = gw._sg_json
        path_len = len(gw._last_path)
        teleop_active = gw._teleop_active
        localization_status = getattr(gw, "_localization_status", None)
        latest_robot_status = getattr(gw, "_latest_robot_status", None)
        odom_timestamps = getattr(gw, "_odom_timestamps", None)
        odom_received_at = odom_timestamps[-1] if odom_timestamps else None
    teleop_clients = gw._teleop_client_count()
    online = _robot_online(
        gw,
        now=now,
        odometry=odometry,
        safety=safety,
        localization_status=localization_status,
        latest_robot_status=latest_robot_status,
        odom_received_at=odom_received_at,
    )

    session = _safe_session(gw)
    icp_quality = float(getattr(gw, "_icp_quality", 0.0))
    localization = build_localization_status_from_parts(
        odometry,
        session,
        icp_quality,
        localization_status,
    )
    navigation = build_navigation_status(gw)
    traffic = _traffic_summary(gw)
    control = {
        "teleop": {
            "active": bool(teleop_active),
            "clients": int(teleop_clients),
            "limits": {
                "linear_mps": float(gw._teleop_max_speed),
                "yaw_rad_s": float(gw._teleop_max_yaw),
            },
        },
        "command_policy": _command_policy(gw),
    }

    return {
        "schema_version": APP_BOOTSTRAP_SCHEMA_VERSION,
        "ts": now,
        "server": {
            "api_version": "v1",
            "time": now,
        },
        "robot": {
            "online": online,
            "has_odometry": odometry is not None,
            "model": model,
        },
        "session": session,
        "safety": safety_summary(safety),
        "localization": localization,
        "navigation": navigation,
        "control": control,
        "map": _map_summary(gw, session),
        "scene": {
            "available": bool(scene_graph_json) and scene_graph_json != "{}",
            "endpoint": CLIENT_LINKS["scene_graph"],
            "layers": _scene_layer_contract(gw),
        },
        "path": {
            "points": path_len,
            "endpoint": CLIENT_LINKS["path"],
        },
        "media": _media_summary(gw),
        "traffic": {
            **traffic,
            "client_policy": _client_traffic_policy(
                gw,
                traffic,
                usage="cold_start_only",
            ),
        },
        "capabilities": _feature_flags(gw),
        "runtime_products": _runtime_product_capabilities(gw),
        "capabilities_endpoint": CLIENT_LINKS["capabilities"],
        "links": client_links(gw),
    }
