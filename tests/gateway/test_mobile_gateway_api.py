"""Tests for mobile-facing LingTu Gateway APIs and compact route profile."""

from __future__ import annotations

import base64
import json
import struct
import time
from types import SimpleNamespace

import pytest

pytestmark = [pytest.mark.sim]

fastapi = pytest.importorskip("fastapi")
from fastapi.testclient import TestClient


def _parse_png_ihdr(png_bytes: bytes) -> tuple[int, int, int, int]:
    assert png_bytes[:8] == b"\x89PNG\r\n\x1a\n"
    length, chunk_type = struct.unpack(">I4s", png_bytes[8:16])
    assert chunk_type == b"IHDR"
    assert length == 13
    width, height, bit_depth, color_type = struct.unpack(">IIBB", png_bytes[16:26])
    assert png_bytes[-12:] == b"\x00\x00\x00\x00IEND\xaeB`\x82"
    return width, height, bit_depth, color_type


# ---------------------------------------------------------------------------
# 1. 2D Minimap rasterizer & HTTP endpoint
# ---------------------------------------------------------------------------


def test_render_minimap_projects_floor_and_walls_and_roundtrips_coords():
    from gateway.maps.minimap import (
        clear_minimap_cache,
        pixel_to_world,
        render_minimap,
        world_to_pixel,
    )

    clear_minimap_cache()
    # Floor points around z=0, walls around z=0.8, ceiling around z=2.8 (should be ignored)
    points = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.02],
        [2.0, 1.0, -0.01],
        [4.0, 3.0, 0.0],
        [0.0, 3.0, 0.85],
        [4.0, 0.0, 0.90],
        [2.0, 2.0, 2.85],  # ceiling: above default 1.8m band
    ]
    rendered = render_minimap(points, resolution_m=0.10, max_dim=256)
    width, height, bit_depth, color_type = _parse_png_ihdr(rendered.png_bytes)
    assert (width, height) == (rendered.width, rendered.height)
    assert bit_depth == 8
    assert color_type == 6  # RGBA
    assert width <= 256 and height <= 256
    assert rendered.rendered_points == 6  # ceiling excluded

    # Coordinate round-trip accuracy within <= 1 cell.
    for wx, wy in [(0.0, 0.0), (2.0, 1.0), (4.0, 3.0)]:
        px, py = world_to_pixel(
            wx,
            wy,
            origin_x=rendered.origin_x,
            origin_y=rendered.origin_y,
            resolution_m=rendered.resolution_m,
            width=rendered.width,
            height=rendered.height,
        )
        rx, ry = pixel_to_world(
            px,
            py,
            origin_x=rendered.origin_x,
            origin_y=rendered.origin_y,
            resolution_m=rendered.resolution_m,
            height=rendered.height,
        )
        assert abs(rx - wx) <= rendered.resolution_m
        assert abs(ry - wy) <= rendered.resolution_m


def test_render_minimap_handles_empty_points():
    from gateway.maps.minimap import render_minimap

    rendered = render_minimap([], max_dim=128)
    width, height, _, _ = _parse_png_ihdr(rendered.png_bytes)
    assert width == 64 and height == 64
    assert rendered.rendered_points == 0


def test_map_minimap_endpoint_png_json_cache_and_errors(monkeypatch):
    from fastapi import FastAPI

    import gateway.maps.routes as map_routes
    from gateway.maps.minimap import clear_minimap_cache

    clear_minimap_cache()
    calls = {"render": 0}
    orig_render = map_routes.render_minimap_cached

    def _counting_render(**kwargs):
        calls["render"] += 1
        return orig_render(**kwargs)

    monkeypatch.setattr(map_routes, "render_minimap_cached", _counting_render)
    monkeypatch.setattr(
        map_routes,
        "_mapd_http_request",
        lambda _gw, payload: (
            {
                "success": False,
                "reason_code": "map_not_found",
            }
            if payload.get("map_id") == "missing"
            else {
                "success": True,
                "map_id": payload["map_id"],
                "content_epoch": 7,
                "frame_id": "map",
                "point_count": 4,
                "returned": 4,
                "points": [
                    [0.0, 0.0, 0.0],
                    [2.0, 0.0, 0.0],
                    [2.0, 2.0, 0.8],
                    [0.0, 2.0, 0.8],
                ],
            }
        ),
    )

    app = FastAPI()
    map_routes.register_map_routes(app, SimpleNamespace())
    client = TestClient(app)

    # PNG default format + immutable cache when content_epoch matches
    res_png = client.get("/api/v1/maps/office/minimap?content_epoch=7&resolution_m=0.1&max_dim=256")
    assert res_png.status_code == 200
    assert res_png.headers["content-type"] == "image/png"
    assert res_png.headers["cache-control"] == "private, max-age=31536000, immutable"
    assert res_png.headers["x-lingtu-map-id"] == "office"
    assert res_png.headers["x-lingtu-content-epoch"] == "7"
    assert res_png.headers["x-lingtu-frame-id"] == "map"
    meta = json.loads(res_png.headers["x-lingtu-minimap-meta"])
    assert meta["map_id"] == "office"
    assert meta["content_epoch"] == 7
    assert meta["coordinate_convention"] == "x_right_y_up_top_left_pixel"
    _parse_png_ihdr(res_png.content)

    # JSON format returns identical PNG bytes base64-encoded
    res_json = client.get("/api/v1/maps/office/minimap?format=json&resolution_m=0.1&max_dim=256")
    assert res_json.status_code == 200
    assert res_json.headers["cache-control"] == "no-store"
    body = res_json.json()
    assert body["ok"] is True
    assert body["map_id"] == "office"
    assert body["content_epoch"] == 7
    assert base64.b64decode(body["image_png_b64"]) == res_png.content
    assert calls["render"] == 2

    # Stale content_epoch -> 409
    res_stale = client.get("/api/v1/maps/office/minimap?content_epoch=6")
    assert res_stale.status_code == 409

    # Missing map -> 404
    res_missing = client.get("/api/v1/maps/missing/minimap")
    assert res_missing.status_code == 404

    # Invalid z bounds -> 400
    res_bad_z = client.get("/api/v1/maps/office/minimap?z_min=2.0&z_max=1.0")
    assert res_bad_z.status_code == 400


# ---------------------------------------------------------------------------
# 2. /ws/events WebSocket stream
# ---------------------------------------------------------------------------


def test_ws_events_snapshot_filter_ping_dynamic_subscribe_and_cleanup():
    from gateway.app_factory import build_gateway_app
    from gateway.gateway_module import GatewayModule

    gw = GatewayModule()
    app = build_gateway_app(gw)
    client = TestClient(app)

    assert len(gw._sse_queues) == 0
    with client.websocket_connect("/ws/events?types=odometry,navigation_status&max_hz=0") as ws:
        snap = ws.receive_json()
        assert snap["type"] == "snapshot"
        assert snap["schema_version"] == 1
        assert "data" in snap

        # Ping / pong roundtrip
        ws.send_json({"type": "ping", "id": "hb-1"})
        pong = ws.receive_json()
        assert pong["type"] == "pong"
        assert pong["id"] == "hb-1"

        # Filtered-out event should not arrive; matching event should arrive
        gw.push_event({"type": "safety", "ok": True})
        gw.push_event({"type": "navigation_status", "state": "EXECUTING"})
        msg = ws.receive_json()
        assert msg["type"] == "navigation_status"
        assert msg["state"] == "EXECUTING"

        # Dynamic subscribe update enables safety events
        ws.send_json({"type": "subscribe", "types": ["safety"], "max_hz": 5})
        ack = ws.receive_json()
        assert ack["type"] == "subscribed"
        assert ack["types"] == ["safety"]
        assert ack["max_hz"] == 5.0

        gw.push_event({"type": "navigation_status", "state": "IDLE"})
        gw.push_event({"type": "safety", "ok": False, "reason": "estop"})
        safety_msg = ws.receive_json()
        assert safety_msg["type"] == "safety"
        assert safety_msg["reason"] == "estop"

    # Disconnecting must cleanly remove the subscriber queue
    assert len(gw._sse_queues) == 0


def test_ws_events_throttles_high_rate_telemetry_without_blocking_discrete_events():
    from gateway.app_factory import build_gateway_app
    from gateway.gateway_module import GatewayModule

    gw = GatewayModule()
    app = build_gateway_app(gw)
    client = TestClient(app)

    with client.websocket_connect("/ws/events?types=odometry,navigation_status&max_hz=5&include_snapshot=0") as ws:
        # Push a burst of odometry + an immediate discrete navigation_status event
        gw.push_event({"type": "odometry", "x": 1.0})
        first = ws.receive_json()
        assert first["type"] == "odometry"
        assert first["x"] == 1.0

        # Immediate burst inside throttle window (200ms at 5 Hz)
        gw.push_event({"type": "odometry", "x": 2.0})
        gw.push_event({"type": "odometry", "x": 3.0})
        gw.push_event({"type": "navigation_status", "state": "ARRIVED"})

        # Discrete navigation_status must pass immediately ahead of throttled odometry
        discrete = ws.receive_json()
        assert discrete["type"] == "navigation_status"
        assert discrete["state"] == "ARRIVED"

        # Trailing-edge latest odometry (x=3.0, coalescing x=2.0) flushes after interval
        trailing = ws.receive_json()
        assert trailing["type"] == "odometry"
        assert trailing["x"] == 3.0


# ---------------------------------------------------------------------------
# 3. Follow stop_active & force_active
# ---------------------------------------------------------------------------


def test_follow_stop_active_and_visual_servo_force_active():
    from gateway.app_factory import build_gateway_app
    from gateway.gateway_module import GatewayModule

    class FakeVisualServo:
        def __init__(self) -> None:
            self.active = True
            self.cancelled: list[tuple[str, str, str]] = []

        def get_servo_status(self):
            if not self.active:
                return {"mode": "idle", "follow_task_id": "", "task_terminal": True}
            return {
                "mode": "follow",
                "follow_task_id": "follow-task-99",
                "product_session_id": "prod-sess-7",
                "task_terminal": False,
            }

        def cancel_follow_task(self, follow_task_id, product_session_id, *, reason="", request_id="", client_id=""):
            self.cancelled.append((follow_task_id, product_session_id, reason))
            self.active = False
            return {"accepted": True, "state": "cancelling", "follow_task_id": follow_task_id}

    servo = FakeVisualServo()
    gw = GatewayModule(product_session_id="prod-sess-7")
    gw._all_modules = {"VisualServoModule": servo}
    published_targets: list[str] = []
    gw.servo_target.subscribe(lambda val: published_targets.append(val))

    app = build_gateway_app(gw)
    client = TestClient(app)

    # 1. Default visual_servo stop without IDs STILL enforces 409 follow_task_ref_required
    r_strict = client.post("/api/v1/visual_servo", json={"mode": "stop", "client_id": "app-1"})
    assert r_strict.status_code == 409
    assert r_strict.json()["error"] == "follow_task_ref_required"
    assert servo.active is True

    # 2. Dedicated POST /api/v1/follow/stop_active cancels active follow cleanly
    r_stop = client.post("/api/v1/follow/stop_active", json={"reason": "user_tap", "client_id": "app-1"})
    assert r_stop.status_code == 200
    body = r_stop.json()
    assert body["accepted"] is True
    assert body["follow_task_id"] == "follow-task-99"
    assert servo.cancelled == [("follow-task-99", "prod-sess-7", "user_tap")]
    assert servo.active is False

    # 3. Calling /api/v1/follow/stop_active when idle is idempotent
    r_idle = client.post("/api/v1/follow/stop_active", json={"client_id": "app-1"})
    assert r_idle.status_code == 200
    idle_body = r_idle.json()
    assert idle_body["accepted"] is True
    assert idle_body["already_stopped"] is True
    assert "stop" in published_targets

    # 4. visual_servo mode="stop" with force_active=True also cancels active follow
    servo.active = True
    r_force = client.post(
        "/api/v1/visual_servo",
        json={"mode": "stop", "force_active": True, "reason": "reconnect_reset", "client_id": "app-2"},
    )
    assert r_force.status_code == 200
    assert r_force.json()["accepted"] is True
    assert servo.active is False
    assert servo.cancelled[-1] == ("follow-task-99", "prod-sess-7", "reconnect_reset")


# ---------------------------------------------------------------------------
# 4. Compact Gateway Profile route pruning
# ---------------------------------------------------------------------------


def test_compact_gateway_profile_prunes_pc_workbench_and_keeps_mobile_core(monkeypatch):
    from gateway.app_factory import build_gateway_app, resolve_gateway_profile
    from gateway.gateway_module import GatewayModule

    monkeypatch.delenv("LINGTU_GATEWAY_PROFILE", raising=False)
    assert resolve_gateway_profile() == "full"

    gw_full = GatewayModule()
    app_full = build_gateway_app(gw_full)
    full_paths = {getattr(r, "path", "") for r in app_full.routes}

    monkeypatch.setenv("LINGTU_GATEWAY_PROFILE", "compact")
    assert resolve_gateway_profile() == "compact"
    gw_compact = GatewayModule()
    app_compact = build_gateway_app(gw_compact)
    compact_paths = {getattr(r, "path", "") for r in app_compact.routes}

    assert app_full.state.gateway_profile == "full"
    assert app_compact.state.gateway_profile == "compact"
    # Compact should prune a substantial number of unnecessary PC/legacy routes
    assert len(full_paths) - len(compact_paths) >= 70

    # Physically deleted legacy routes must not exist in either profile
    deleted_legacy = {
        "/map/viewer",
        "/api/v1/webrtc/go2rtc/status",
        "/api/v1/places",
        "/api/v1/places/resolve",
        "/api/v1/diagnostics/plugins",
    }
    for path in deleted_legacy:
        assert path not in full_paths, f"expected legacy {path} deleted from full profile"
        assert path not in compact_paths, f"expected legacy {path} deleted from compact profile"

    # Removed PC workbench / non-mobile routes must be absent in compact
    pruned_expected = {
        "/api/v1/agent/conversations",
        "/api/v1/agent/connections/codex/login",
        "/api/v1/agent/workspaces",
        "/api/v1/geography/map-config",
        "/api/v1/recordings/start",
        "/api/v1/recordings",
        "/api/v1/maps/{name}/scene.glb",
        "/api/v1/maps/{name}/voxels/edit",
        "/api/v1/maps/environment/layers",
        "/api/v1/inspection/acceptance",
        "/api/v1/inspection/schedules",
        "/api/v1/memory/temporal",
    }
    for path in pruned_expected:
        assert path in full_paths, f"expected {path} in full profile"
        assert path not in compact_paths, f"expected {path} pruned from compact profile"

    # Essential mobile/App + robot routes must remain mounted in compact
    required_compact = {
        "/api/v1/app/bootstrap",
        "/api/v1/app/capabilities",
        "/api/v1/state",
        "/api/v1/health",
        "/api/v1/readiness",
        "/api/v1/mode",
        "/api/v1/stop",
        "/api/v1/estop/reset",
        "/api/v1/lease",
        "/api/v1/goal",
        "/api/v1/navigate/click",
        "/api/v1/navigation/status",
        "/api/v1/navigation/cancel",
        "/api/v1/path",
        "/api/v1/slam/maps",
        "/api/v1/maps/{name}/minimap",
        "/api/v1/maps/{name}/preview",
        "/api/v1/maps/{name}/no_go",
        "/api/v1/map/save",
        "/api/v1/map/rename",
        "/api/v1/locations",
        "/api/v1/localization/status",
        "/api/v1/localization/relocalizations",
        "/api/v1/explore/start",
        "/api/v1/explore/stop",
        "/api/v1/explore/status",
        "/api/v1/visual_servo",
        "/api/v1/follow/stop_active",
        "/api/v1/webrtc/whep",
        "/api/v1/webrtc/status",
        "/api/v1/camera/snapshot",
        "/api/v1/events",
        "/ws/events",
        "/ws/teleop",
        "/ws/camera",
        "/ws/cloud",
        "/ws/scan",
    }
    missing = required_compact - compact_paths
    assert missing == set()


# Follow stop_active falls back to gw._compiled_product_session_id when servo status omits it.
def test_follow_stop_session_fallback():
    from gateway.app_factory import build_gateway_app
    from gateway.gateway_module import GatewayModule

    class FakeVisualServo:
        def __init__(self) -> None:
            self.cancelled: list[tuple[str, str, str]] = []

        def get_servo_status(self):
            return {"mode": "follow", "follow_task_id": "follow-task-42", "task_terminal": False}

        def cancel_follow_task(self, follow_task_id, product_session_id, *, reason="", request_id="", client_id=""):
            self.cancelled.append((follow_task_id, product_session_id, reason))
            return {"accepted": True, "state": "cancelling", "follow_task_id": follow_task_id}

    servo = FakeVisualServo()
    gw = GatewayModule(product_session_id="compiled-sess-9")
    gw._all_modules = {"VisualServoModule": servo}
    client = TestClient(build_gateway_app(gw))

    res = client.post("/api/v1/follow/stop_active", json={"reason": "mobile_stop", "client_id": "app-1"})
    assert res.status_code == 200
    body = res.json()
    assert body["accepted"] is True
    assert body["product_session_id"] == "compiled-sess-9"
    assert servo.cancelled == [("follow-task-42", "compiled-sess-9", "mobile_stop")]


# Compact profile omits pruned routes from bootstrap, capabilities, traffic, and state links.
def test_compact_metadata_hides_pruned():
    from gateway.app_factory import build_gateway_app
    from gateway.gateway_module import GatewayModule

    gw = GatewayModule()
    app = build_gateway_app(gw, profile="compact")
    client = TestClient(app)
    mounted = {getattr(r, "path", "") for r in app.routes}

    for path in (
        "/api/v1/app/bootstrap",
        "/api/v1/app/capabilities",
        "/api/v1/app/traffic",
        "/api/v1/state",
    ):
        res = client.get(path)
        assert res.status_code == 200, path
        links = {k: v for k, v in res.json()["links"].items() if v is not None}
        dead = {k: v for k, v in links.items() if v not in mounted}
        assert dead == {}, f"{path} advertised unmounted links: {dead}"

    caps = client.get("/api/v1/app/capabilities").json()
    assert caps["features"]["runtime_dataflow"] is False
    for group, endpoints in caps["endpoints"].items():
        for name, spec in endpoints.items():
            assert spec["path"] in mounted, f"unmounted endpoint {group}.{name}: {spec['path']}"
    assert client.get("/api/v1/app/bootstrap").json()["capabilities"]["runtime_dataflow"] is False
