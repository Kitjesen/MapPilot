"""Contract tests for Python SDK sync and async multi-point waypoint APIs."""

from __future__ import annotations

import asyncio
from typing import Any

import pytest

from lingtu.sdk import AsyncLingTuClient, LingTuClient, Pose2D, Position
from lingtu.sdk.models import CommandResult
from lingtu.sdk.navigation import _normalize_waypoint


class _RecordingClient:
    """In-memory transport double capturing HTTP paths and JSON payloads."""

    def __init__(self, *, status_sequence: list[dict[str, Any]] | None = None) -> None:
        self.calls: list[tuple[str, str, Any]] = []
        self._status_sequence = list(status_sequence or [])
        self._status_idx = 0

    def _command(self, path: str, body: dict[str, Any]) -> CommandResult:
        self.calls.append(("COMMAND", path, body))
        return CommandResult(
            ok=True,
            accepted=True,
            task_id="wp-task-1",
            request_id=body.get("request_id"),
            raw={"ok": True, "accepted": True, "task_id": "wp-task-1"},
        )

    def _get(self, path: str) -> dict[str, Any]:
        self.calls.append(("GET", path, None))
        if self._status_sequence:
            idx = min(self._status_idx, len(self._status_sequence) - 1)
            self._status_idx += 1
            return self._status_sequence[idx]
        return {"ok": True, "active": False, "mission": None}

    def _request_json(self, path: str, body: dict[str, Any]) -> dict[str, Any]:
        self.calls.append(("POST", path, body))
        return {
            "ok": True,
            "feasible": True,
            "total_distance_m": 6.5,
            "ordered_indices": [0, 1],
            "legs": [],
            "path": [{"x": 0.0, "y": 0.0, "z": 0.35}, {"x": 2.0, "y": 0.0, "z": 0.35}],
        }


def test_normalize_waypoint_variants() -> None:
    assert _normalize_waypoint({"x": 1.0, "y": 2.0, "dwell_s": 3.0}) == {
        "x": 1.0,
        "y": 2.0,
        "dwell_s": 3.0,
    }
    assert _normalize_waypoint(Pose2D(x=1.5, y=2.5, yaw=0.7)) == {
        "x": 1.5,
        "y": 2.5,
        "yaw": 0.7,
    }
    assert _normalize_waypoint(Position(x=3.0, y=4.0, z=0.5)) == {
        "x": 3.0,
        "y": 4.0,
        "z": 0.5,
    }
    assert _normalize_waypoint((1, 2)) == {"x": 1.0, "y": 2.0}
    assert _normalize_waypoint((1, 2, 0.4)) == {"x": 1.0, "y": 2.0, "z": 0.4}
    assert _normalize_waypoint([1, 2, 0.4, 1.5]) == {
        "x": 1.0,
        "y": 2.0,
        "z": 0.4,
        "yaw": 1.5,
    }
    with pytest.raises(ValueError):
        _normalize_waypoint((1,))


def test_sync_navigation_waypoint_lifecycle_and_preview() -> None:
    client = LingTuClient("http://127.0.0.1:5050")
    rec = _RecordingClient(
        status_sequence=[
            {"ok": True, "active": True, "mission": {"task_id": "wp-task-1", "state": "EXECUTING"}},
            {"ok": True, "active": False, "mission": {"task_id": "wp-task-1", "state": "SUCCEEDED"}},
        ]
    )
    client.navigation._client = rec  # type: ignore[assignment]

    res = client.navigation.go_waypoints(
        [(1.0, 0.0), Position(x=3.0, y=1.0, z=0.4), Pose2D(x=4.0, y=2.0, yaw=1.57)],
        loop_mode="return_home",
        failure_policy="skip",
        optimize_order=True,
        acceptance_radius_m=0.35,
        max_speed_mps=0.8,
        request_id="req-start-1",
    )
    assert res.ok and res.task_id == "wp-task-1" and res.request_id == "req-start-1"

    method, path, body = rec.calls[-1]
    assert (method, path) == ("COMMAND", "/api/v1/navigation/waypoints")
    assert body["loop_mode"] == "return_home"
    assert body["failure_policy"] == "skip"
    assert body["optimize_order"] is True
    assert body["default_radius_m"] == 0.35
    assert body["default_speed_mps"] == 0.8
    assert len(body["waypoints"]) == 3

    client.navigation.patrol([(0.0, 0.0), (5.0, 0.0)], ping_pong=True, loops=2)
    _, path, body = rec.calls[-1]
    assert path == "/api/v1/navigation/waypoints"
    assert body["loop_mode"] == "ping_pong"
    assert body["loop_count"] == 2

    client.navigation.append_waypoints([(6.0, 1.0)], pass_through=False)
    assert rec.calls[-1][1] == "/api/v1/navigation/waypoints/append"
    assert rec.calls[-1][2]["pass_through"] is False

    client.navigation.skip_waypoint()
    assert rec.calls[-1][1] == "/api/v1/navigation/waypoints/skip"

    client.navigation.jump_to_waypoint(2)
    assert rec.calls[-1][1] == "/api/v1/navigation/waypoints/jump"
    assert rec.calls[-1][2]["target_index"] == 2

    client.navigation.pause_waypoints()
    assert rec.calls[-1][1] == "/api/v1/navigation/waypoints/pause"

    client.navigation.resume_waypoints()
    assert rec.calls[-1][1] == "/api/v1/navigation/waypoints/resume"

    client.navigation.cancel_waypoints()
    assert rec.calls[-1][1] == "/api/v1/navigation/waypoints/cancel"

    preview = client.navigation.preview_route([(1.0, 0.0), (2.0, 1.0)], optimize_order=True, closed_loop=True)
    assert preview["feasible"] is True
    assert rec.calls[-1][1] == "/api/v1/navigation/plan/multi"
    assert rec.calls[-1][2]["optimize_order"] is True
    assert rec.calls[-1][2]["closed_loop"] is True

    done = client.navigation.wait_for_waypoints("wp-task-1", timeout=2.0, poll_interval=0.01)
    assert done["state"] == "SUCCEEDED"


def test_wait_for_waypoints_raises_on_failure() -> None:
    client = LingTuClient("http://127.0.0.1:5050")
    rec = _RecordingClient(
        status_sequence=[
            {
                "ok": True,
                "active": False,
                "mission": {"task_id": "wp-fail", "state": "FAILED", "reason": "waypoint_blocked"},
            }
        ]
    )
    client.navigation._client = rec  # type: ignore[assignment]

    with pytest.raises(RuntimeError, match="waypoint_blocked"):
        client.navigation.wait_for_waypoints("wp-fail", timeout=1.0, poll_interval=0.01)


def test_async_navigation_waypoint_delegation() -> None:
    async_client = AsyncLingTuClient("http://127.0.0.1:5050")
    rec = _RecordingClient(
        status_sequence=[
            {"ok": True, "active": False, "mission": {"task_id": "wp-task-1", "state": "SUCCEEDED"}},
        ]
    )
    async_client._client.navigation._client = rec  # type: ignore[assignment]

    async def _run() -> None:
        started = await async_client.navigation.go_waypoints([(1.0, 2.0), (3.0, 4.0)])
        assert started.ok
        await async_client.navigation.append_waypoints([(5.0, 6.0)])
        await async_client.navigation.skip_waypoint()
        await async_client.navigation.jump_to_waypoint(1)
        await async_client.navigation.pause_waypoints()
        await async_client.navigation.resume_waypoints()
        preview = await async_client.navigation.preview_route([(1.0, 2.0), (3.0, 4.0)])
        assert preview["feasible"] is True
        finished = await async_client.navigation.wait_for_waypoints("wp-task-1", timeout=1.0, poll_interval=0.01)
        assert finished["state"] == "SUCCEEDED"
        await async_client.navigation.cancel_waypoints()

    asyncio.run(_run())
    paths = [call[1] for call in rec.calls]
    assert "/api/v1/navigation/waypoints" in paths
    assert "/api/v1/navigation/waypoints/append" in paths
    assert "/api/v1/navigation/waypoints/jump" in paths
    assert "/api/v1/navigation/plan/multi" in paths
