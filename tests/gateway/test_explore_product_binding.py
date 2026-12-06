"""Explore mode binding and native runtime validation tests."""

from __future__ import annotations

import asyncio
import time
from types import SimpleNamespace

from fastapi import FastAPI

from gateway.routes.operations import register_operation_routes
from gateway.services.exploration import exploration
from lingtu.mode_controller import ModeState
from lingtu.switch_contracts import MapArtifactIdentity, MapIdentity


def _status(
    *,
    product_session_id: str = "persistent",
    variant: str = "live",
    active: bool = False,
    paused: bool = False,
    boot_id: str = "explore-boot-a",
) -> dict:
    map_backed = variant == "map"
    return {
        "schema_version": "lingtu.explore.status.v2",
        "endpoint": "lingtu_explore_dds",
        "boot_id": boot_id,
        "stamp_s": time.time(),
        "route": variant,
        "ready": True,
        "active": active,
        "paused": paused,
        "state": "paused" if paused else ("running" if active else "idle"),
        "product_session_id": product_session_id,
        "pending_goal": None,
        "pending_segment": None,
        "input": {"odometry_age_s": 0.1, "snapshot_age_s": 0.1},
        "map": {
            "frame_id": "map",
            "map_id": "yard" if map_backed else "",
            "map_content_epoch": 3 if map_backed else 0,
            "reset_epoch": 2,
            "generation": 9,
            "live": not map_backed,
        },
        "counters": {"odometry_messages": 3, "snapshot_messages": 4},
    }


def _gateway(*, mode: str = "explore", route: str | None = "live", session_id: str = "persistent") -> SimpleNamespace:
    map_identity = (
        MapIdentity(
            map_id="yard",
            content_epoch=3,
            frame_id="map",
            artifacts=(MapArtifactIdentity("POINTCLOUD", "file:///maps/yard/map.pcd"),),
        )
        if route == "map"
        else None
    )
    state = ModeState(
        mode=mode,
        env="real",
        map_name="North Yard" if route == "map" else None,
        map_identity=map_identity,
        explore_route=route if mode == "explore" else None,
        session_id=session_id,
    )
    return SimpleNamespace(
        _mode_controller=SimpleNamespace(current_mode=lambda: state),
        _session_mode="exploring" if mode == "explore" else "idle",
        _exploring=False,
        _explorer_stop_available=lambda: True,
        _end_exploration=lambda: {"accepted": True, "backend": "tare", "runtime": "native_dds"},
        _go2rtc_upstream="",
        push_event=lambda _event: None,
    )


def test_explore_binding_validates_live_and_map_modes(monkeypatch) -> None:
    monkeypatch.setattr(exploration, "_native_status", lambda: _status(variant="live"))
    live = exploration.external_explore_binding(_gateway(mode="explore", route="live"))
    assert live["managed"] is True
    assert live["valid"] is True
    assert live["variant"] == "live"

    monkeypatch.setattr(exploration, "_native_status", lambda: _status(variant="map"))
    saved = exploration.external_explore_binding(_gateway(mode="explore", route="map"))
    assert saved["valid"] is True
    assert saved["map_id"] == "yard"
    assert saved["map_name"] == "North Yard"

    non_explore = exploration.external_explore_binding(_gateway(mode="teleop_avoid", route=None))
    assert non_explore["managed"] is False
    assert non_explore["valid"] is False
    assert "explore_mode_not_active" in non_explore["blockers"]


def test_explore_binding_rejects_missing_boot_id_and_session_mismatch(monkeypatch) -> None:
    monkeypatch.setattr(exploration, "_native_status", lambda: _status(boot_id=""))
    missing_boot = exploration.external_explore_binding(_gateway())
    assert missing_boot["valid"] is False
    assert "native_exploration_boot_identity_missing" in missing_boot["blockers"]

    monkeypatch.setattr(exploration, "_native_status", lambda: _status(product_session_id="other"))
    mismatch = exploration.external_explore_binding(_gateway(session_id="persistent"))
    assert mismatch["valid"] is False
    assert "native_exploration_product_session_mismatch" in mismatch["blockers"]


def test_explore_stop_route_stops_native_exploration_directly() -> None:
    gw = _gateway(mode="explore", route="live")
    app = FastAPI()
    register_operation_routes(app, gw)
    endpoint = next(route.endpoint for route in app.routes if getattr(route, "path", None) == "/api/v1/explore/stop")
    result = asyncio.run(endpoint())
    assert result["status"]["accepted"] is True
    assert result["status"]["backend"] == "tare"
