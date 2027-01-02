from __future__ import annotations

import asyncio
import base64
import math
import os
from typing import Any

import cv2
import numpy as np
import pytest

from decision.openxnav import (
    CameraIntrinsics,
    CameraView,
    GnssSnapshot,
    LidarPixelRaycaster,
    MotionPhase,
    ObservationTicket,
    OpenXNavActionPorts,
    OpenXNavAgent,
    OpenXNavToolExecutor,
    Pose3D,
    PoseHistoryBuffer,
    RobotMotionState,
    RobotPosture,
    RollingLidarVoxelMap,
    build_camera_extrinsic,
    split_equirectangular_4views,
)
from decision.semantic_navigation.route_provider import AmapRouteClient, GeoReference
from gateway.services.geography import plan_geographic_route


def _make_blank_view(view_idx: int, name: str, body_pose: Pose3D, yaw_off: float) -> CameraView:
    img = np.full((240, 320, 3), 128, dtype=np.uint8)
    intr = CameraIntrinsics.from_hfov(320, 240, 90.0)
    T = build_camera_extrinsic(body_pose, mount_offset_body_m=(0.0, 0.0, 0.45), view_yaw_rad=yaw_off)
    return CameraView(view_idx=view_idx, name=name, image_bgr=img, intrinsics=intr, T_world_cam=T)


def test_pose_buffer_slerp_and_capture_time_raycast_immune_to_vlm_latency() -> None:
    buf = PoseHistoryBuffer()
    # Robot moves along +X at 1.2 m/s while turning steadily in yaw.
    for i in range(60):
        t = i * 0.1
        buf.push(Pose3D.from_xyz_rpy(t, x=1.2 * t, y=0.2 * t, z=0.35, yaw=0.15 * t))

    p_mid = buf.interpolate(1.05)
    assert p_mid is not None
    assert p_mid.x == pytest.approx(1.2 * 1.05, abs=1e-4)
    assert p_mid.y == pytest.approx(0.2 * 1.05, abs=1e-4)
    assert p_mid.yaw == pytest.approx(0.15 * 1.05, abs=1e-3)

    # Populate rolling 3D LiDAR floor plane (z = 0.0 m) across x in [-2, 16], y in [-6, 6].
    xs, ys = np.meshgrid(np.linspace(-2.0, 16.0, 181), np.linspace(-6.0, 6.0, 121))
    floor_pts = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    voxel_map = RollingLidarVoxelMap(voxel_size_m=0.12)
    assert voxel_map.ingest_world_points(floor_pts, robot_xyz=(1.2, 0.2, 0.35), stamp_s=1.0) > 1000

    # Capture ticket at t = 1.0 s (robot at x=1.2, y=0.2, z=0.35, yaw=0.15 rad).
    capture_pose = buf.interpolate(1.0)
    assert capture_pose is not None
    view0 = _make_blank_view(0, "front", capture_pose, 0.0)
    ticket = ObservationTicket(
        obs_id="obs_0001",
        capture_ts=1.0,
        body_pose=capture_pose,
        views=(view0,),
    )

    # Project a known floor target 5 m straight ahead in view 0 into normalized pixel (u, v).
    # In camera frame (+X right, +Y down, +Z fwd), ground is at y_cam = +0.80 m, z_cam = 5.0 m.
    target_cam = np.array([0.0, 0.80, 5.0], dtype=np.float64)
    target_world = view0.T_world_cam[:3, :3] @ target_cam + view0.T_world_cam[:3, 3]
    u_px = view0.intrinsics.cx + view0.intrinsics.fx * (target_cam[0] / target_cam[2])
    v_px = view0.intrinsics.cy + view0.intrinsics.fy * (target_cam[1] / target_cam[2])
    u_norm = u_px / (view0.intrinsics.width - 1)
    v_norm = v_px / (view0.intrinsics.height - 1)

    # Even 4 s later after the robot moved > 4.8 m away, casting from the capture-time ticket
    # anchors g_t on the exact original world point without RGB-D depth.
    raycaster = LidarPixelRaycaster(voxel_map, support_height_m=0.35)
    rg = raycaster.project_pixel_to_3d(ticket, 0, u_norm, v_norm)
    assert rg.ok, f"raycast failed: {rg.reason}"
    assert rg.source == "lidar_voxel"
    err_xy = math.hypot(rg.goal_xyz[0] - target_world[0], rg.goal_xyz[1] - target_world[1])
    assert err_xy < 0.20, f"expected capture-time raycast error < 20 cm, got {err_xy:.3f} m"


def test_equirectangular_4views_projection_and_axes() -> None:
    # Color-code 4 quadrants of a 360-deg equirectangular image (lon=0 center is front):
    # cols: [0..1/8] & [7/8..1]=back(blue), [1/8..3/8]=left(yellow), [3/8..5/8]=front(red), [5/8..7/8]=right(green)
    h, w = 128, 256
    eq = np.zeros((h, w, 3), dtype=np.uint8)
    eq[:, :] = (255, 0, 0)  # back = blue (BGR)
    eq[:, w // 8 : 3 * w // 8] = (0, 255, 255)  # left = yellow
    eq[:, 3 * w // 8 : 5 * w // 8] = (0, 0, 255)  # front = red
    eq[:, 5 * w // 8 : 7 * w // 8] = (0, 255, 0)  # right = green

    body = Pose3D.from_xyz_rpy(0.0, 0.0, 0.0, 0.35, yaw=0.0)
    ticket = split_equirectangular_4views(eq, body_pose=body, obs_id="pano_1", capture_ts=0.0, out_size=(64, 64))
    assert len(ticket.views) == 4
    expected_bgr = [
        (0, 0, 255),    # 0: front = red
        (0, 255, 0),    # 1: right = green
        (255, 0, 0),    # 2: back = blue
        (0, 255, 255),  # 3: left = yellow
    ]
    expected_fwd = [
        (1.0, 0.0, 0.0),
        (0.0, -1.0, 0.0),
        (-1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
    ]
    for view, bgr, fwd in zip(ticket.views, expected_bgr, expected_fwd):
        center = tuple(int(c) for c in view.image_bgr[32, 32])
        assert center == bgr, f"view {view.name} color mismatch: got {center}, expected {bgr}"
        z_axis = view.T_world_cam[:3, 2]
        assert np.allclose(z_axis, fwd, atol=1e-6)


def test_two_timescale_async_loop_zero_wait_and_background_compaction() -> None:
    xs, ys = np.meshgrid(np.linspace(-2.0, 40.0, 200), np.linspace(-4.0, 4.0, 41))
    floor_pts = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    vmap = RollingLidarVoxelMap(voxel_size_m=0.15)
    vmap.ingest_world_points(floor_pts, robot_xyz=(0.0, 0.0, 0.35), stamp_s=0.0)
    raycaster = LidarPixelRaycaster(vmap, support_height_m=0.35)

    dispatched: list[dict[str, Any]] = []
    stops: list[str] = []
    step_counter = {"n": 0}

    def capture_ticket() -> ObservationTicket:
        n = step_counter["n"]
        step_counter["n"] += 1
        pose = Pose3D.from_xyz_rpy(float(n), x=float(n) * 0.8, y=0.0, z=0.35, yaw=0.0)
        return ObservationTicket(
            obs_id=f"obs_{n:03d}",
            capture_ts=float(n),
            body_pose=pose,
            views=(_make_blank_view(0, "front", pose, 0.0),),
        )

    def dispatch_goal(**kwargs: Any) -> dict[str, Any]:
        dispatched.append(dict(kwargs))
        return {"ok": True, "accepted": True, "task_id": kwargs["task_id"]}

    def stop_motion(reason: str) -> dict[str, Any]:
        stops.append(reason)
        return {"ok": True}

    turn_num = {"k": 0}

    async def mock_vlm(messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> dict[str, Any]:
        assert len(tools) == 5
        await asyncio.sleep(0.015)  # Simulate VLM reasoning latency
        k = turn_num["k"]
        turn_num["k"] += 1
        if k >= 18:
            return {
                "role": "assistant",
                "content": "Target reached.",
                "tool_calls": [
                    {
                        "id": f"call_{k}",
                        "type": "function",
                        "function": {"name": "stop", "arguments": '{"success": true, "summary": "arrived"}'},
                    }
                ],
            }
        return {
            "role": "assistant",
            "content": f"Step {k}: heading forward",
            "tool_calls": [
                {
                    "id": f"call_{k}",
                    "type": "function",
                    "function": {
                        "name": "move_pixel",
                        "arguments": f'{{"obs_id": "obs_{k:03d}", "view_idx": 0, "u": 0.5, "v": 0.72}}',
                    },
                }
            ],
        }

    compaction_calls = {"count": 0}

    async def slow_summarizer(digest: str) -> str:
        compaction_calls["count"] += 1
        await asyncio.sleep(0.025)
        return f"Compacted memory #{compaction_calls['count']} ({len(digest)} chars)"

    agent = OpenXNavAgent(
        capture_ticket=capture_ticket,
        vlm_turn=mock_vlm,
        raycaster=raycaster,
        ports=OpenXNavActionPorts(dispatch_goal=dispatch_goal, stop_motion=stop_motion),
        max_steps=30,
        min_cycle_interval_s=0.0,
        trigger_compaction_steps=6,
        keep_recent_steps=3,
    )

    result = asyncio.run(agent.run("Walk down the hallway and stop at the exit", summarizer=slow_summarizer))
    assert result.success is True
    assert result.steps_executed == 19
    assert result.total_wait_s == 0.0
    assert result.compaction_count >= 2, f"expected >=2 background compactions, got {result.compaction_count}"
    assert len(dispatched) == 18
    # Every move_pixel hot-swapped onto navd with continue_motion=True and the same session task_id!
    task_ids = {d["task_id"] for d in dispatched}
    assert len(task_ids) == 1
    assert all(d["continue_motion"] is True for d in dispatched)
    assert "pilot_stop" in stops


def test_outdoor_daxuerd_amap_poi_route_image_and_gateway_route_e2e(monkeypatch: pytest.MonkeyPatch) -> None:
    import threading

    from sim.tools.vln_sim.amap_mock.server import create_amap_mock_server

    server = create_amap_mock_server(host="127.0.0.1", port=0)
    base_url = f"http://127.0.0.1:{server.server_address[1]}"
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        georef = GeoReference(origin_lat_deg=31.3025, origin_lng_deg=121.5092, origin_alt_m=6.0)
        amap_client = AmapRouteClient(base_url=base_url, api_key="mock-key", georef=georef)

        # 1. Verify Gateway's standalone plan_geographic_route against live amap_mock (WGS84 -> GCJ02).
        monkeypatch.setenv("AMAP_BASE_URL", base_url)
        monkeypatch.setenv("AMAP_WEB_KEY", "mock-key")
        pois = amap_client.search_poi("咖啡")
        assert pois, "expected POIs from Daxue Rd amap_mock"
        dest_poi = pois[0]
        gw_route = plan_geographic_route(
            origin_lng=121.5092,
            origin_lat=31.3025,
            dest_lng=dest_poi.lnglat[0],
            dest_lat=dest_poi.lnglat[1],
            origin_datum="WGS84",
            dest_datum="GCJ02",
        )
        assert gw_route["ok"] is True
        assert gw_route["distance_m"] > 0.0
        assert len(gw_route["polyline_gcj02"]) >= 2

        # 2. Verify OpenXNavAgent end-to-end: poi_search -> map_route_image (PNG in VLM ctx!) -> move_pixel -> stop.
        vmap = RollingLidarVoxelMap(voxel_size_m=0.15)
        raycaster = LidarPixelRaycaster(vmap, support_height_m=0.35)
        dispatched: list[dict[str, Any]] = []
        seen_route_image_in_ctx = {"yes": False}

        def capture_ticket() -> ObservationTicket:
            pose = Pose3D.from_xyz_rpy(1.0, x=0.0, y=0.0, z=0.35, yaw=0.0)
            return ObservationTicket(
                obs_id="street_01",
                capture_ts=1.0,
                body_pose=pose,
                views=(_make_blank_view(0, "front", pose, 0.0),),
                gnss=GnssSnapshot(latitude=31.3025, longitude=121.5092, altitude=6.0, accuracy_m=0.02, heading_deg=90.0, fix_type=4),
            )

        turn = {"i": 0}

        async def mock_outdoor_vlm(messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> dict[str, Any]:
            i = turn["i"]
            turn["i"] += 1
            if i == 0:
                return {
                    "role": "assistant",
                    "tool_calls": [
                        {"id": "c0", "type": "function", "function": {"name": "poi_search", "arguments": '{"query": "咖啡"}'}}
                    ],
                }
            if i == 1:
                return {
                    "role": "assistant",
                    "tool_calls": [
                        {
                            "id": "c1",
                            "type": "function",
                            "function": {
                                "name": "map_route_image",
                                "arguments": (
                                    f'{{"dest_lng": {dest_poi.lnglat[0]}, "dest_lat": {dest_poi.lnglat[1]}, '
                                    f'"dest_name": "{dest_poi.name}", "dest_id": "{dest_poi.poi_id}"}}'
                                ),
                            },
                        }
                    ],
                }
            if i == 2:
                # Confirm the top-down route PNG arrived in VLM's multimodal image context!
                for msg in messages:
                    content = msg.get("content")
                    if isinstance(content, list):
                        for part in content:
                            if part.get("type") == "image_url" and str(part["image_url"]["url"]).startswith("data:image/png;base64,"):
                                seen_route_image_in_ctx["yes"] = True
                return {
                    "role": "assistant",
                    "tool_calls": [
                        {"id": "c2", "type": "function", "function": {"name": "move_pixel", "arguments": '{"obs_id": "street_01", "view_idx": 0, "u": 0.5, "v": 0.72}'}}
                    ],
                }
            return {
                "role": "assistant",
                "tool_calls": [
                    {"id": "c3", "type": "function", "function": {"name": "stop", "arguments": '{"success": true, "summary": "delivered"}'}}
                ],
            }

        agent = OpenXNavAgent(
            capture_ticket=capture_ticket,
            vlm_turn=mock_outdoor_vlm,
            raycaster=raycaster,
            ports=OpenXNavActionPorts(
                dispatch_goal=lambda **kw: (dispatched.append(kw), {"ok": True})[1],
                stop_motion=lambda r: {"ok": True, "reason": r},
                amap_client=amap_client,
            ),
            min_cycle_interval_s=0.0,
        )
        res = asyncio.run(agent.run("去附近咖啡店买杯咖啡"))
        assert res.success is True
        assert seen_route_image_in_ctx["yes"] is True
        assert len(dispatched) == 1
        assert dispatched[0]["continue_motion"] is True

        # Verify the emitted route PNG decodes cleanly to a 640x640 RGB image.
        route_ev = next(ev for ev in res.events if ev.tool_name == "map_route_image")
        assert route_ev.route_image_data_url is not None
        raw_png = base64.b64decode(route_ev.route_image_data_url.split(",", 1)[1])
        decoded = cv2.imdecode(np.frombuffer(raw_png, dtype=np.uint8), cv2.IMREAD_COLOR)
        assert decoded is not None and decoded.shape == (640, 640, 3)
    finally:
        server.shutdown()
        server.server_close()


def test_gateway_openxnav_http_routes(monkeypatch) -> None:
    """FastAPI route registration, 422 coordinate checks, and OpenXNav lifecycle."""
    import threading

    from fastapi import FastAPI
    from fastapi.testclient import TestClient
    from sim.tools.vln_sim.amap_mock.server import create_amap_mock_server

    from gateway.routes.commands import register_command_routes

    server = create_amap_mock_server(host="127.0.0.1", port=0)
    base_url = f"http://127.0.0.1:{server.server_address[1]}"
    threading.Thread(target=server.serve_forever, daemon=True).start()
    monkeypatch.setenv("AMAP_BASE_URL", base_url)
    monkeypatch.setenv("AMAP_WEB_KEY", "mock-key")

    class _StubOpenXNavRuntime:
        def __init__(self) -> None:
            self.running = False
            self.last_instruction = ""

        def start(self, instruction: str, body: dict[str, Any]) -> dict[str, Any]:
            self.running = True
            self.last_instruction = instruction
            return {"ok": True, "running": True, "instruction": instruction}

        def stop(self) -> dict[str, Any]:
            self.running = False
            return {"ok": True, "running": False}

        def status(self) -> dict[str, Any]:
            return {"running": self.running, "instruction": self.last_instruction}

    class _StubGateway:
        _openxnav_runtime = _StubOpenXNavRuntime()

    app = FastAPI()
    register_command_routes(app, _StubGateway(), profile="compact")
    client = TestClient(app)
    try:
        # Bad coordinates must fail with HTTP 422 at the entry boundary.
        bad = client.post("/api/v1/geography/route", json={"destination": {"longitude": "nan", "latitude": 31.3}})
        assert bad.status_code == 422

        # Valid Amap mock route returns GCJ-02 polyline and distance.
        ok_route = client.post(
            "/api/v1/geography/route",
            json={
                "origin": {"longitude": 121.5092, "latitude": 31.3025, "datum": "WGS84"},
                "destination": {"longitude": 121.5150, "latitude": 31.3040, "datum": "GCJ02"},
            },
        )
        assert ok_route.status_code == 200
        body = ok_route.json()
        assert body["ok"] is True
        assert len(body["polyline_gcj02"]) >= 2

        # OpenXNav start/status/stop lifecycle + 422 on empty body.
        assert client.post("/api/v1/openxnav/start", json={}).status_code == 422
        started = client.post(
            "/api/v1/openxnav/start",
            json={"destination": {"name": "大学路咖啡店", "longitude": 121.515, "latitude": 31.304}},
        )
        assert started.status_code == 200
        assert started.json()["running"] is True
        assert client.get("/api/v1/openxnav/status").json()["running"] is True
        assert client.post("/api/v1/openxnav/stop").json()["running"] is False
    finally:
        server.shutdown()
        server.server_close()


def test_amap_workbench_config_verify_and_poi_flow(monkeypatch, tmp_path) -> None:
    """Interactive Amap workbench saves amap.json, verifies web_key, searches POIs, and renders route PNG."""
    import importlib.util
    import threading

    from fastapi.testclient import TestClient
    from sim.tools.vln_sim.amap_mock.server import create_amap_mock_server

    from decision.semantic_navigation.route_provider import AmapRouteClient, GeoReference
    from gateway.services.geography import proxy_amap_service

    cfg_file = tmp_path / "amap.json"
    monkeypatch.setenv("LINGTU_AMAP_CONFIG", str(cfg_file))
    for k in ("LINGTU_AMAP_KEY", "LINGTU_AMAP_SECURITY_CODE", "AMAP_WEB_KEY", "AMAP_API_KEY"):
        monkeypatch.delenv(k, raising=False)

    server = create_amap_mock_server(host="127.0.0.1", port=0)
    base_url = f"http://127.0.0.1:{server.server_address[1]}"
    threading.Thread(target=server.serve_forever, daemon=True).start()
    monkeypatch.setenv("AMAP_BASE_URL", base_url)

    spec = importlib.util.spec_from_file_location("amap_workbench", "scripts/amap_workbench.py")
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    client = TestClient(mod.create_app())

    try:
        # 1. HTML page loads cleanly and initial config reports missing.
        page = client.get("/")
        assert page.status_code == 200
        assert "灵途导航配置台" in page.text
        init_cfg = client.get("/api/v1/geography/map-config").json()
        assert init_cfg["state"] == "missing"
        assert init_cfg["has_web_key"] is False

        # 2. Save all 3 keys via PUT and verify masked response + AmapRouteClient disk fallback.
        saved = client.put(
            "/api/v1/geography/map-config",
            json={"key": "demo-js-key", "security_code": "demo-scode", "web_key": "demo-web-key"},
        )
        assert saved.status_code == 200
        s_json = saved.json()
        assert s_json["state"] == "configured"
        assert s_json["key"] == "demo-js-key"
        assert s_json["has_web_key"] is True
        assert "demo-scode" not in saved.text
        assert "demo-web-key" not in saved.text

        amap_client = AmapRouteClient(base_url=base_url, georef=GeoReference(31.3025, 121.5092))
        assert amap_client.api_key == "demo-web-key"

        # 3. Verify key + POI search + route + 640x640 top-down PNG preview against amap_mock.
        assert client.post("/api/v1/geography/verify", json={}).json()["ok"] is True
        poi_resp = client.post("/api/v1/geography/poi-search", json={"keywords": "咖啡"})
        assert poi_resp.status_code == 200
        pois = poi_resp.json()["pois"]
        assert len(pois) >= 1

        dest = pois[0]
        route_resp = client.post(
            "/api/v1/geography/route",
            json={
                "origin": {"longitude": 121.5092, "latitude": 31.3025, "datum": "WGS84"},
                "destination": {"longitude": dest["longitude"], "latitude": dest["latitude"], "datum": "GCJ02"},
            },
        )
        assert route_resp.status_code == 200
        route_data = route_resp.json()
        assert route_data["ok"] is True

        prev_resp = client.post(
            "/api/v1/geography/route-preview",
            json={"route": route_data, "dest_name": dest["name"]},
        )
        assert prev_resp.status_code == 200
        assert prev_resp.json()["image_data_url"].startswith("data:image/png;base64,")

        # 4. Path traversal in /_AMapService proxy must be rejected with 400.
        st, _, _ = proxy_amap_service("../etc/passwd", "x=1")
        assert st == 400
    finally:
        server.shutdown()
        server.server_close()


# Verify low-level posture gates (DAMPING veto, SIT_IDLE stand-up, Wait brake hold & resume)
# and read-only motion state feedback inside the VLM observation prompt.
def test_state_gate_posture_and_brake_hold() -> None:
    xs, ys = np.meshgrid(np.linspace(-1.0, 12.0, 100), np.linspace(-3.0, 3.0, 41))
    floor_pts = np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])
    vmap = RollingLidarVoxelMap(voxel_size_m=0.14)
    vmap.ingest_world_points(floor_pts, robot_xyz=(0.0, 0.0, 0.45), stamp_s=0.0)
    raycaster = LidarPixelRaycaster(vmap, support_height_m=0.45)

    pose = Pose3D.from_xyz_rpy(1.0, 0.0, 0.0, 0.45, yaw=0.0)
    dispatched: list[dict[str, Any]] = []
    holds: list[tuple[str, bool]] = []
    posture_reqs: list[tuple[str, str]] = []
    stops: list[str] = []

    def _make_ticket(obs_id: str, ms: RobotMotionState) -> ObservationTicket:
        return ObservationTicket(
            obs_id=obs_id,
            capture_ts=1.0,
            body_pose=pose,
            views=(_make_blank_view(0, "front", pose, 0.0),),
            motion_state=ms,
        )

    # 1. DAMPING hard-vetoes move_pixel without ever dispatching a goal.
    ex = OpenXNavToolExecutor(
        session_task_id="gate-test",
        raycaster=raycaster,
        ports=OpenXNavActionPorts(
            dispatch_goal=lambda **kw: (dispatched.append(kw), {"ok": True})[1],
            stop_motion=lambda r: (stops.append(r), {"ok": True})[1],
            hold_motion=lambda r, lock: (holds.append((r, lock)), {"ok": True})[1],
            set_posture=lambda p, r: (posture_reqs.append((p, r)), {"ok": True})[1],
        ),
    )
    t_damp = _make_ticket("obs_damp", RobotMotionState(posture=RobotPosture.DAMPING, motion_phase=MotionPhase.STOPPED))
    assert "posture=damping" in t_damp.pose_summary_text()
    ex.register_ticket(t_damp)
    res_damp = asyncio.run(ex.execute("move_pixel", {"obs_id": "obs_damp", "view_idx": 0, "u": 0.5, "v": 0.72}))
    assert res_damp.ok is False
    assert res_damp.payload["error"] == "robot_in_damping_state"
    assert not dispatched and not posture_reqs

    # 2. SIT_IDLE auto-stands via set_posture("stand") before dispatching.
    t_sit = _make_ticket("obs_sit", RobotMotionState(posture=RobotPosture.SIT_IDLE, motion_phase=MotionPhase.IDLE))
    ex.register_ticket(t_sit)
    res_sit = asyncio.run(ex.execute("move_pixel", {"obs_id": "obs_sit", "view_idx": 0, "u": 0.5, "v": 0.72}))
    assert res_sit.ok is True
    assert posture_reqs == [("stand", "pilot_move")]
    assert len(dispatched) == 1
    assert ex.motion_state.posture is RobotPosture.WALKING

    # 3. Wait engages active BRAKE_HOLD; invalid sky click must NOT release brake.
    res_wait = asyncio.run(ex.execute("wait", {"seconds": 3.0, "reason": "elevator_ride"}))
    assert res_wait.ok is True
    assert res_wait.payload["brake_locked"] is True
    assert holds[-1] == ("pilot_wait:elevator_ride", True)
    assert ex.motion_state.posture is RobotPosture.BRAKE_HOLD

    res_sky = asyncio.run(ex.execute("move_pixel", {"obs_id": "obs_sit", "view_idx": 0, "u": 0.5, "v": 0.10}))
    assert res_sky.ok is False
    assert ex.motion_state.brake_locked is True
    assert len(holds) == 1  # Brake stayed locked on invalid sky click!

    # 4. Valid move_pixel after Wait releases brake first, then dispatches goal.
    res_resume = asyncio.run(ex.execute("move_pixel", {"obs_id": "obs_sit", "view_idx": 0, "u": 0.5, "v": 0.72}))
    assert res_resume.ok is True
    assert holds[-1] == ("pilot_resume_move", False)
    assert ex.motion_state.brake_locked is False
    assert len(dispatched) == 2

    # 5. Stop halts to STAND_IDLE / STOPPED.
    res_stop = asyncio.run(ex.execute("stop", {"success": True, "summary": "arrived"}))
    assert res_stop.terminal is True
    assert ex.motion_state.posture is RobotPosture.STAND_IDLE
    assert ex.motion_state.motion_phase is MotionPhase.STOPPED
    assert "pilot_stop" in stops


# Verify vertical-surface voxels stop downward rays and distant scan-ring gaps bridge cleanly.
def test_raycaster_vertical_wall_and_ring_gap() -> None:
    vmap = RollingLidarVoxelMap(voxel_size_m=0.14)
    # Build a vertical counter wall at x = 4.0 m, z in [0.4, 1.1] m and a far pillar at x = 9.5 m with ring gap.
    ys = np.linspace(-1.0, 1.0, 30)
    zs = np.linspace(0.42, 1.05, 10)
    yy, zz = np.meshgrid(ys, zs)
    wall = np.column_stack([np.full(yy.size, 4.0), yy.ravel(), zz.ravel()])
    far_rings = np.vstack([
        np.column_stack([np.full(15, 9.5), np.linspace(-0.5, 0.5, 15), np.full(15, 0.74)]),
        np.column_stack([np.full(15, 9.5), np.linspace(-0.5, 0.5, 15), np.full(15, 1.02)]),
    ])
    vmap.ingest_world_points(np.vstack([wall, far_rings]), robot_xyz=(0.0, 0.0, 0.45), stamp_s=0.0)
    rc = LidarPixelRaycaster(vmap, support_height_m=0.45)

    pose = Pose3D.from_xyz_rpy(0.0, 0.0, 0.0, 0.45, yaw=0.0)
    v0 = _make_blank_view(0, "front", pose, 0.0)
    ticket = ObservationTicket("obs_w", 0.0, pose, (v0,))

    # Downward ray aimed at vertical wall z = 0.65 m must stop at x ~ 4.0 m, not pass through.
    rg_wall = rc.project_pixel_to_3d(ticket, 0, 0.5, 0.54, standoff_m=0.0)
    assert rg_wall.ok and rg_wall.source == "lidar_voxel"
    assert abs(rg_wall.hit_xyz[0] - 4.0) < 0.25

    # Near-horizontal ray aimed into the 0.28 m Z gap between distant scan rings at x = 9.5 m.
    pose_far = Pose3D.from_xyz_rpy(0.0, 0.0, 0.0, 0.43, yaw=0.0)
    vf = _make_blank_view(0, "front", pose_far, 0.0)
    t_far = ObservationTicket("obs_f", 0.0, pose_far, (vf,))
    # Ray height at x=9.5 is z=0.88 m (midway between 0.74 and 1.02 m rings); clear near wall first.
    vmap_far = RollingLidarVoxelMap(voxel_size_m=0.14)
    vmap_far.ingest_world_points(far_rings, robot_xyz=(0.0, 0.0, 0.43), stamp_s=0.0)
    rg_far = LidarPixelRaycaster(vmap_far, support_height_m=0.43).project_pixel_to_3d(t_far, 0, 0.5, 0.5, standoff_m=0.0)
    assert rg_far.ok and rg_far.source == "lidar_voxel"
    # With nbr_xy=1 at t>=6 m, hit lands within 2*voxel_size (0.28 m) of x=9.5 m.
    assert abs(rg_far.hit_xyz[0] - 9.5) < 0.30


# Verify VLM receives live motion_state text and Wait brake-hold transitions across OpenXNavAgent turns.
def test_agent_loop_motion_feedback_and_wait_hold() -> None:
    xs, ys = np.meshgrid(np.linspace(-1.0, 12.0, 100), np.linspace(-3.0, 3.0, 41))
    vmap = RollingLidarVoxelMap(voxel_size_m=0.14)
    vmap.ingest_world_points(np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)]), robot_xyz=(0.0, 0.0, 0.45), stamp_s=0.0)
    raycaster = LidarPixelRaycaster(vmap, support_height_m=0.45)

    sim_state = {"brake": False, "phase": MotionPhase.IDLE, "posture": RobotPosture.STAND_IDLE}
    seen_texts: list[str] = []
    hold_log: list[bool] = []
    n_obs = {"k": 0}

    def capture_ticket() -> ObservationTicket:
        k = n_obs["k"]
        n_obs["k"] += 1
        pose = Pose3D.from_xyz_rpy(float(k), 0.5 * k, 0.0, 0.45, yaw=0.0)
        ms = RobotMotionState(
            posture=sim_state["posture"],
            motion_phase=sim_state["phase"],
            speed_mps=0.0 if sim_state["brake"] else 0.8,
            pitch_deg=6.5,
            brake_locked=sim_state["brake"],
        )
        return ObservationTicket(f"obs_{k}", float(k), pose, (_make_blank_view(0, "front", pose, 0.0),), motion_state=ms)

    def hold_motion(reason: str, lock: bool) -> dict[str, Any]:
        hold_log.append(lock)
        sim_state["brake"] = lock
        sim_state["posture"] = RobotPosture.BRAKE_HOLD if lock else RobotPosture.STAND_IDLE
        sim_state["phase"] = MotionPhase.WAITING if lock else MotionPhase.IDLE
        return {"ok": True}

    def dispatch_goal(**kw: Any) -> dict[str, Any]:
        sim_state["brake"] = False
        sim_state["posture"] = RobotPosture.WALKING
        sim_state["phase"] = MotionPhase.MOVING
        return {"ok": True}

    turn = {"i": 0}

    async def mock_vlm(messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> dict[str, Any]:
        last_parts = messages[-1]["content"]
        seen_texts.append(last_parts[0]["text"])
        i = turn["i"]
        turn["i"] += 1
        if i == 0:
            return {"role": "assistant", "tool_calls": [{"id": "c0", "type": "function", "function": {"name": "wait", "arguments": '{"seconds": 0.5, "reason": "escalator_hold"}'}}]}
        if i == 1:
            return {"role": "assistant", "tool_calls": [{"id": "c1", "type": "function", "function": {"name": "move_pixel", "arguments": '{"obs_id": "obs_1", "view_idx": 0, "u": 0.5, "v": 0.72}'}}]}
        return {"role": "assistant", "tool_calls": [{"id": "c2", "type": "function", "function": {"name": "stop", "arguments": '{"success": true, "summary": "done"}'}}]}

    agent = OpenXNavAgent(
        capture_ticket=capture_ticket,
        vlm_turn=mock_vlm,
        raycaster=raycaster,
        ports=OpenXNavActionPorts(
            dispatch_goal=dispatch_goal,
            stop_motion=lambda r: {"ok": True},
            hold_motion=hold_motion,
        ),
        min_cycle_interval_s=0.0,
    )
    res = asyncio.run(agent.run("乘扶梯并在到达后前进"))
    assert res.success is True
    assert hold_log == [True, False]
    assert "state=WAITING posture=brake_hold" in seen_texts[1]
    assert "brake=LOCKED" in seen_texts[1]
    assert "pitch=+6.5deg" in seen_texts[1]
    assert "state=MOVING posture=walking" in seen_texts[2]
    assert res.events[0].brake_locked is True
    assert res.events[1].brake_locked is False
