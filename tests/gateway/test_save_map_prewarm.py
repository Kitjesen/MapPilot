"""Unit tests for best-effort post-SaveMap async navd prewarm trigger."""

from __future__ import annotations

import threading
from pathlib import Path
from types import SimpleNamespace

from fastapi import FastAPI
from fastapi.testclient import TestClient

from gateway.maps import routes as map_routes
from gateway.schemas import MapSaveRequest


class _RecordingNavCommands:
    def __init__(self, *, fail: bool = False) -> None:
        self.calls: list[dict[str, object]] = []
        self.fail = fail
        self.called = threading.Event()

    def prewarm_map(self, **kwargs: object) -> dict[str, object]:
        self.calls.append(dict(kwargs))
        self.called.set()
        if self.fail:
            raise RuntimeError("navd offline")
        return {"accepted": True, "reason": "prewarm_queued"}


def test_get_operation_succeeded_triggers_prewarm_and_deduplicates_per_epoch(
    tmp_path: Path, monkeypatch
) -> None:
    map_dir = tmp_path / "factory_a"
    map_dir.mkdir()
    (map_dir / "map.pcd").write_bytes(b"pcd")
    (map_dir / ".content_epoch").write_text("5\n", encoding="utf-8")

    nav = _RecordingNavCommands()
    gw = SimpleNamespace(_nav_commands=nav)

    monkeypatch.setattr(
        map_routes,
        "_mapd_http_request",
        lambda _gw, _cmd: {
            "success": True,
            "status": {
                "job_id": "save_1",
                "map_id": "factory_a",
                "state": "SUCCEEDED",
                "phase": "DONE",
                "map_dir": str(map_dir),
            },
        },
    )

    app = FastAPI()
    map_routes.register_map_routes(app, gw)
    with TestClient(app) as client:
        first = client.get("/api/v1/maps/operations/save_1")
        assert first.status_code == 200
        assert nav.called.wait(timeout=2.0)
        assert len(nav.calls) == 1
        assert nav.calls[0] == {
            "map_path": str(map_dir / "map.pcd"),
            "map_id": "factory_a",
            "map_content_epoch": 5,
            "map_frame": "map",
            "reason": "save_map_prewarm",
        }

        # Polling the same SUCCEEDED save again must be deduplicated.
        second = client.get("/api/v1/maps/operations/save_1")
        assert second.status_code == 200
        assert len(nav.calls) == 1

        # Saving a new content_epoch for the same map_id triggers a fresh prewarm.
        nav.called.clear()
        (map_dir / ".content_epoch").write_text("6\n", encoding="utf-8")
        third = client.get("/api/v1/maps/operations/save_1")
        assert third.status_code == 200
        assert nav.called.wait(timeout=2.0)
        assert len(nav.calls) == 2
        assert nav.calls[1]["map_content_epoch"] == 6


def test_get_operation_running_or_failed_does_not_trigger_prewarm(
    tmp_path: Path, monkeypatch
) -> None:
    map_dir = tmp_path / "factory_b"
    map_dir.mkdir()
    (map_dir / ".content_epoch").write_text("2\n", encoding="utf-8")

    nav = _RecordingNavCommands()
    gw = SimpleNamespace(_nav_commands=nav)
    state_holder = {"state": "RUNNING"}

    monkeypatch.setattr(
        map_routes,
        "_mapd_http_request",
        lambda _gw, _cmd: {
            "success": True,
            "status": {
                "job_id": "save_2",
                "map_id": "factory_b",
                "state": state_holder["state"],
                "map_dir": str(map_dir),
            },
        },
    )

    app = FastAPI()
    map_routes.register_map_routes(app, gw)
    with TestClient(app) as client:
        assert client.get("/api/v1/maps/operations/save_2").status_code == 200
        state_holder["state"] = "FAILED"
        assert client.get("/api/v1/maps/operations/save_2").status_code == 200
    assert nav.calls == []


def test_save_map_prewarm_failure_never_fails_http_response(
    tmp_path: Path, monkeypatch
) -> None:
    map_dir = tmp_path / "factory_c"
    map_dir.mkdir()
    (map_dir / "map.pcd").write_bytes(b"pcd")

    nav = _RecordingNavCommands(fail=True)
    gw = SimpleNamespace(
        _nav_commands=nav,
        _get_slam_profile=lambda: "native_dds",
    )
    monkeypatch.setattr(
        map_routes,
        "_mapd_http_request",
        lambda _gw, _cmd: {
            "success": True,
            "map_id": "factory_c",
            "state": "SUCCEEDED",
            "map_dir": str(map_dir),
            "content_epoch": 9,
        },
    )

    app = FastAPI()
    map_routes.register_map_routes(app, gw)
    with TestClient(app) as client:
        resp = client.post(
            "/api/v1/map/save",
            json=MapSaveRequest(name="factory_c").model_dump(),
        )
    assert resp.status_code == 200
    assert resp.json()["success"] is True
    assert nav.called.wait(timeout=2.0)
    assert nav.calls[0]["map_id"] == "factory_c"
    assert nav.calls[0]["map_content_epoch"] == 9
