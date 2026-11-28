"""Tests for the unified lingtu CLI (up / mode / status / down)."""

from __future__ import annotations

import json
from typing import Any

import lingtu.control as control_mod


def test_cli_mode_sends_http_switch_request(monkeypatch, capsys) -> None:
    captured: list[tuple[str, str, dict[str, Any] | None]] = []

    def fake_request(method: str, path: str, *, body=None, gateway_url=None, timeout_s=10.0):
        captured.append((method, path, dict(body) if body else None))
        return {
            "ok": True,
            "mode": body["mode"],
            "active_map": body.get("map_name"),
            "teleop_avoid": body.get("teleop_avoid", True),
        }

    monkeypatch.setattr(control_mod, "_gateway_json_request", fake_request)

    rc = control_mod.main(
        ["mode", "nav", "--map", "warehouse", "--initial-pose", "1.0", "2.0", "0.5", "--json"]
    )
    assert rc == 0
    assert captured == [
        (
            "POST",
            "/api/v1/mode/switch",
            {
                "mode": "nav",
                "reason": "cli_mode_switch",
                "map_name": "warehouse",
                "initial_pose": [1.0, 2.0, 0.5],
            },
        )
    ]
    out = json.loads(capsys.readouterr().out)
    assert out["mode"] == "nav"
    assert out["active_map"] == "warehouse"


def test_cli_mode_map_toggle_avoid_flag(monkeypatch) -> None:
    captured: list[dict[str, Any]] = []

    def fake_request(method: str, path: str, *, body=None, **_kw):
        captured.append(dict(body or {}))
        return {"ok": True, "mode": "map", "teleop_avoid": body["teleop_avoid"]}

    monkeypatch.setattr(control_mod, "_gateway_json_request", fake_request)

    assert control_mod.main(["mode", "map", "--no-avoid"]) == 0
    assert captured[-1]["teleop_avoid"] is False
    assert control_mod.main(["mode", "map", "--avoid"]) == 0
    assert captured[-1]["teleop_avoid"] is True


def test_cli_status_prefers_live_gateway_mode(monkeypatch, capsys) -> None:
    monkeypatch.setattr(
        control_mod,
        "_gateway_json_request",
        lambda method, path, **_kw: {
            "available": True,
            "mode": "teleop_avoid",
            "teleop_avoid": True,
            "active_map": None,
        },
    )
    assert control_mod.main(["status", "--json"]) == 0
    out = json.loads(capsys.readouterr().out)
    assert out["ok"] is True
    assert out["mode"] == "teleop_avoid"


def test_cli_rejects_retired_switch_and_serve_actions() -> None:
    for retired in ("switch", "serve", "stop"):
        try:
            control_mod.main([retired])
        except SystemExit as exc:
            assert exc.code == 2
        else:
            raise AssertionError(f"retired action {retired!r} should be rejected")
