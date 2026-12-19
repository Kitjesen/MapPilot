"""HTTP mode-switching and native explore status tests for GatewayModule."""

from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Any

import pytest
from fastapi.testclient import TestClient

from gateway.gateway_module import GatewayModule
from gateway.routes.mode import _stop_gateway_exploration
from lingtu.mode_controller import RuntimeModeController
from lingtu.switch_contracts import MAP_ACTIVATION_TOKEN_SCHEMA


class _FakeNav:
    def __init__(self) -> None:
        self.calls: list[tuple[str, dict[str, Any]]] = []

    def stop_motion(self, reason: str = "stop", *, request_id: str = "") -> bool:
        self.calls.append(("stop_motion", {"reason": reason, "request_id": request_id}))
        return True

    def configure_mode(self, **kwargs: Any) -> dict[str, Any]:
        self.calls.append(("configure_mode", dict(kwargs)))
        return {"accepted": True, "reason": "ok"}

    def configure_exploration_route(self, **kwargs: Any) -> dict[str, Any]:
        self.calls.append(("configure_exploration_route", dict(kwargs)))
        return {"accepted": True, "reason": "ok"}

    def slam_command(self, action: str, **kwargs: Any) -> dict[str, Any]:
        self.calls.append(("slam_command", {"action": action, **kwargs}))
        return {"success": True, "action": action, "message": "ok"}

    def stop_exploration(
        self,
        exploration_run_id: str,
        product_session_id: str,
        reason: str = "operator_stop",
    ) -> dict[str, Any]:
        self.calls.append(
            (
                "stop_exploration",
                {
                    "run_id": exploration_run_id,
                    "session_id": product_session_id,
                    "reason": reason,
                },
            )
        )
        return {"accepted": True, "reason": "ok"}


def _clear_map(operation: str, _map_name: str | None, _timeout_s: float) -> dict[str, Any]:
    return {
        "schema_version": MAP_ACTIVATION_TOKEN_SCHEMA,
        "operation": operation,
        "accepted": True,
        "message": "ok",
    }


# GatewayModule exposes /api/v1/mode (GET, /switch, /stop) alongside legacy POST /api/v1/mode.
def test_mode_routes_mounted(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.setenv("LINGTU_ENV", "sim")
    monkeypatch.setenv("LINGTU_SESSION_ROOT", str(tmp_path))
    monkeypatch.setenv("LINGTU_RECORDING_BIN", "")
    monkeypatch.setattr(RuntimeModeController, "_wait_for_stop", lambda _self, _req: None)

    nav = _FakeNav()
    gw = GatewayModule(port=0, grpc_port=0)
    gw._compiled_env = "sim"
    gw._nav_commands = nav
    gw._mode_controller = RuntimeModeController(
        env="sim",
        profile="standard",
        nav_commands=nav,
        map_activator=_clear_map,
        environment={"LINGTU_SESSION_ROOT": str(tmp_path), "LINGTU_RECORDING_BIN": ""},
    )
    gw.setup()
    try:
        with TestClient(gw._app) as client:
            status = client.get("/api/v1/mode")
            assert status.status_code == 200
            assert status.json()["mode"] == "teleop_avoid"

            switched = client.post("/api/v1/mode/switch", json={"mode": "explore"})
            assert switched.status_code == 200
            assert switched.json()["mode"] == "explore"
            assert switched.json()["explore_route"] == "live"

            stopped = client.post("/api/v1/mode/stop", json={"reason": "test_stop"})
            assert stopped.status_code == 200
            assert stopped.json()["mode"] == "teleop_avoid"
    finally:
        gw.stop()


# Leaving explore via GatewayModule passes run_id and session_id to stop_exploration.
def test_gateway_stops_explore_with_ids(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    explore_status = tmp_path / "explore.status.json"
    explore_status.write_text(
        json.dumps(
            {
                "active": True,
                "state": "segment_executing",
                "exploration_run_id": "exp-42",
                "product_session_id": "sess-9",
                "stamp_s": time.time(),
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("LINGTU_ENV", "sim")
    monkeypatch.setenv("LINGTU_SESSION_ROOT", str(tmp_path))

    nav = _FakeNav()
    gw = GatewayModule(port=0, grpc_port=0)
    gw._compiled_env = "sim"
    gw._nav_commands = nav
    gw._exploring = True

    _stop_gateway_exploration(gw, "mode_switch:teleop_avoid")

    assert gw._exploring is False
    assert nav.calls == [
        (
            "stop_exploration",
            {"run_id": "exp-42", "session_id": "sess-9", "reason": "mode_switch:teleop_avoid"},
        )
    ]


# /api/v1/explore/status surfaces native 3D explore progress, planner stats, and rolling counters.
def test_explore_status_3d_fields(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    explore_status = tmp_path / "explore.status.json"
    explore_status.write_text(
        json.dumps(
            {
                "schema_version": "lingtu.explore.status.v2",
                "route": "live",
                "state": "segment_executing",
                "reason": "live_route_replan_accepted:ok",
                "active": True,
                "paused": False,
                "ready": True,
                "exploration_run_id": "exp-3d",
                "map": {"frame_id": "map", "map_id": "", "map_content_epoch": 0, "live": True},
                "pending_goal": None,
                "pending_segment": {"x": 4.2, "y": -1.5, "request_id": "seg-7", "phase": "executing"},
                "planner": {
                    "frontier_cells": 38,
                    "frontier_clusters": 4,
                    "keypose_nodes": 12,
                    "covered_cells": 210,
                    "route_targets": 3,
                },
                "counters": {
                    "plans": 5,
                    "segment_requests": 4,
                    "segment_terminals": 2,
                    "rolling_replans": 2,
                },
                "stamp_s": time.time(),
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("LINGTU_ENV", "sim")
    monkeypatch.setenv("LINGTU_SESSION_ROOT", str(tmp_path))

    gw = GatewayModule(port=0, grpc_port=0)
    gw._compiled_env = "sim"
    gw.setup()
    try:
        with TestClient(gw._app) as client:
            resp = client.get("/api/v1/explore/status")
            assert resp.status_code == 200
            body = resp.json()
            assert body["available"] is True
            assert body["active"] is True
            assert body["ready"] is True
            assert body["run_id"] == "exp-3d"
            assert body["route"] == "live"
            assert body["pending_segment"]["phase"] == "executing"
            assert body["planner"]["frontier_clusters"] == 4
            assert body["counters"]["rolling_replans"] == 2
            assert body["counters"]["segment_terminals"] == 2

            alias = client.get("/api/v1/exploration/status")
            assert alias.status_code == 200
            assert alias.json()["run_id"] == "exp-3d"
    finally:
        gw.stop()
