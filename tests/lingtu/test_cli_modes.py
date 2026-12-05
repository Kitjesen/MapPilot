"""Tests for the unified lingtu CLI (up / mode / status / down)."""

from __future__ import annotations

import json
from typing import Any
from unittest.mock import Mock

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


def test_mode_dry_run_no_http(monkeypatch, capsys) -> None:
    request = Mock(return_value={"ok": True})
    monkeypatch.setattr(control_mod, "_gateway_json_request", request)
    rc = control_mod.main(["mode", "map", "--dry-run", "--json"])
    request.assert_not_called()
    assert rc == 2
    assert "--dry-run" in json.loads(capsys.readouterr().out)["error"]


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


# Verify --gateway-impl passthrough on `up` in real env and rejection in sim env.
def test_cli_up_gateway_impl(capsys) -> None:
    rc = control_mod.main(
        ["up", "--profile", "standard", "--robot", "doso/thunder_v4", "--env", "real", "--gateway-impl", "rust", "--dry-run", "--json"]
    )
    assert rc == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["ok"] is True
    assert payload["gateway_impl"] == "rust"

    rc_sim = control_mod.main(
        ["up", "--profile", "standard", "--robot", "doso/thunder_v4", "--env", "sim", "--gateway-impl", "rust", "--dry-run", "--json"]
    )
    assert rc_sim == 2
    err = json.loads(capsys.readouterr().out)
    assert "--gateway-impl is only valid with --env real" in err["error"]
