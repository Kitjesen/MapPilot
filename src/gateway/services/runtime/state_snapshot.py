"""Stable state snapshot helpers for GatewayModule."""

from __future__ import annotations

from typing import Any

from gateway.navigation.status import build_navigation_status
from gateway.services.host.app_bootstrap import (
    CLIENT_LINKS,
    _map_summary,
    _media_summary,
    client_links,
)
from gateway.services.runtime.runtime_facts import capture_runtime_facts
from gateway.services.runtime.runtime_status import build_localization_status_from_parts, safe_lease, safe_session
from gateway.services.runtime.safety_status import safety_summary

STATE_SNAPSHOT_SCHEMA_VERSION = 4


def build_state_snapshot(gw: Any) -> dict[str, Any]:
    """Return the current session, localization, and navigation snapshot."""
    from gateway.navigation.commands import navigation_commands
    from gateway.routes.mode import mode_status_payload

    mode = (
        mode_status_payload(gw)
        if getattr(gw, "_mode_controller", None) is not None or navigation_commands(gw) is not None
        else None
    )
    facts = capture_runtime_facts(gw)
    now = facts["ts"]
    teleop_clients = gw._teleop_client_count()

    session = safe_session(gw)
    localization = build_localization_status_from_parts(
        facts["odometry"],
        session,
        facts["icp_quality"],
        facts["localization_status"],
        gw=gw,
    )
    navigation = build_navigation_status(gw, facts=facts)
    state_lock = getattr(gw, "_state_lock", None)
    if state_lock is not None:
        with state_lock:
            latest_robot_status = getattr(gw, "_latest_robot_status", None)
            robot_status = dict(latest_robot_status) if isinstance(latest_robot_status, dict) else None
    else:
        latest_robot_status = getattr(gw, "_latest_robot_status", None)
        robot_status = dict(latest_robot_status) if isinstance(latest_robot_status, dict) else None
    return {
        "schema_version": STATE_SNAPSHOT_SCHEMA_VERSION,
        "ts": now,
        "server": {
            "api_version": "v1",
            "time": now,
        },
        "lease": safe_lease(gw),
        "teleop": {
            "active": facts["teleop_active"],
            "clients": int(teleop_clients),
        },
        "mode": mode,
        "session": session,
        "safety": safety_summary(facts["navigation_state"]),
        "localization": localization,
        "navigation": navigation,
        "visual_servo": facts["visual_servo_status"],
        "robot_status": robot_status,
        "map": _map_summary(gw, session),
        "scene": {
            "available": bool(facts["scene_graph_json"]) and facts["scene_graph_json"] != "{}",
            "endpoint": CLIENT_LINKS["scene_graph"],
        },
        "path": {
            "points": facts["path_len"],
            "endpoint": CLIENT_LINKS["path"],
        },
        "media": _media_summary(gw),
        "links": client_links(gw),
    }
