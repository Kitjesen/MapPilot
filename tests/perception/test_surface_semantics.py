"""Tests for the thin SurfaceSemanticsModule Zenoh RPC bridge."""

from __future__ import annotations

import pytest

from perception.surface_semantics_module import SurfaceSemanticsModule
from transport.zenoh_client import ZenohBusUnavailableError


def test_status_rpc_roundtrip_and_publishes_stream() -> None:
    calls: list[dict] = []
    published: list[dict] = []

    def fake_query(payload: dict) -> dict:
        calls.append(payload)
        return {
            "ok": True,
            "available": True,
            "runtime": "rust",
            "active": True,
            "labels": {
                "dirt_path": {"risk": 0.0, "steppable": 1.0, "preferred_area": 1.0},
                "water_puddle": {"risk": 1.0, "steppable": 0.0, "preferred_area": 0.0},
            },
            "overrides": {},
        }

    mod = SurfaceSemanticsModule(query_topic="rt/perception/surface_semantics/query", query_fn=fake_query)
    mod.surface_status.subscribe(published.append)
    try:
        res = mod.get_surface_semantics()
        assert calls == [{"op": "get_status"}]
        assert res["ok"] is True
        assert res["runtime"] == "rust"
        assert len(published) == 1
        assert published[0]["labels"]["dirt_path"]["preferred_area"] == 1.0
        assert mod.health() == {
            "runtime": "rust",
            "query_topic": "rt/perception/surface_semantics/query",
            "available": True,
            "last_error": "",
        }
    finally:
        mod.stop()


def test_set_surface_preferences_validates_and_normalizes() -> None:
    calls: list[dict] = []

    def fake_query(payload: dict) -> dict:
        calls.append(payload)
        return {"ok": True, "available": True, "runtime": "rust", "overrides": {"grass": {"risk": 1.0}}}

    mod = SurfaceSemanticsModule(query_fn=fake_query)
    try:
        res = mod.set_surface_preferences(
            avoid=[" water_puddle ", "", "grass"],
            prefer=" dirt_path ",
            allow=["gravel"],
            labels={" Mud ": {"risk": 0.9, "steppable": 0.2, "preferred_area": 0.0}},
            instruction="  keep to dry trails  ",
            reset=False,
        )
        assert res["ok"] is True
        assert calls == [
            {
                "op": "set_preferences",
                "avoid": ["water_puddle", "grass"],
                "prefer": ["dirt_path"],
                "allow": ["gravel"],
                "reset": False,
                "labels": {"mud": {"risk": 0.9, "steppable": 0.2, "preferred_area": 0.0}},
                "instruction": "keep to dry trails",
            }
        ]

        with pytest.raises(ValueError, match="strings"):
            mod.set_surface_preferences(avoid=[123])  # type: ignore[list-item]
        with pytest.raises(ValueError, match="mapping"):
            mod.set_surface_preferences(labels="not-a-dict")  # type: ignore[arg-type]
        with pytest.raises(ValueError, match="instruction"):
            mod.set_surface_preferences(instruction=42)  # type: ignore[arg-type]
    finally:
        mod.stop()


def test_offline_fallback_when_daemon_unavailable() -> None:
    def none_query(_payload: dict) -> None:
        return None

    def down_query(_payload: dict) -> dict:
        raise ZenohBusUnavailableError("zenoh unavailable")

    mod_none = SurfaceSemanticsModule(query_fn=none_query)
    mod_down = SurfaceSemanticsModule(query_fn=down_query)
    try:
        r1 = mod_none.get_surface_semantics()
        assert r1["ok"] is False
        assert r1["available"] is False
        assert r1["error"] == "surfaced_unavailable"
        assert mod_none.health()["available"] is False

        r2 = mod_down.set_surface_preferences(avoid=["mud"])
        assert r2["ok"] is False
        assert r2["available"] is False
        assert r2["error"] == "surfaced_unavailable"
        assert mod_down.health()["available"] is False
    finally:
        mod_none.stop()
        mod_down.stop()
