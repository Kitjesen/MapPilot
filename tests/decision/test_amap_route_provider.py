"""Unit tests for Amap v5/v3 route client, WGS84/GCJ02/ENU transforms, and RouteFollower."""

from __future__ import annotations

import json
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import pytest

from decision.semantic_navigation.route_provider import (
    AmapAPIError,
    AmapRouteClient,
    GeoReference,
    RouteFollower,
    WalkFacility,
    format_lnglat,
    gcj02_to_wgs84,
    parse_walking_response,
    wgs84_to_gcj02,
)

SHANGHAI_DAXUERD_GEOREF = GeoReference(
    origin_lat_deg=31.304120,
    origin_lng_deg=121.508210,
    origin_alt_m=5.0,
    world_to_enu_yaw_deg=0.0,
    gcj02_enabled=True,
)


def test_wgs84_gcj02_and_enu_roundtrip():
    lng, lat = 121.508210, 31.304120
    g_lng, g_lat = wgs84_to_gcj02(lng, lat)
    # In China, GCJ-02 shifts coordinates by a few hundred meters (~0.002-0.006 deg).
    assert abs(g_lng - lng) > 0.001
    assert abs(g_lat - lat) > 0.001

    inv_lng, inv_lat = gcj02_to_wgs84(g_lng, g_lat)
    assert abs(inv_lng - lng) < 1e-6
    assert abs(inv_lat - lat) < 1e-6

    # Outside China must remain identity.
    assert wgs84_to_gcj02(-122.4194, 37.7749) == (-122.4194, 37.7749)

    for x_m, y_m in ((0.0, 0.0), (26.0, -4.5), (160.2, 9.4)):
        a_lng, a_lat = SHANGHAI_DAXUERD_GEOREF.local_to_amap(x_m, y_m)
        rx, ry = SHANGHAI_DAXUERD_GEOREF.amap_to_local(a_lng, a_lat)
        assert math.hypot(rx - x_m, ry - y_m) < 0.05


def test_parse_walking_flat_nested_and_escalator_filter():
    georef = SHANGHAI_DAXUERD_GEOREF
    p0 = format_lnglat(*georef.local_to_amap(0.0, 0.0))
    p1 = format_lnglat(*georef.local_to_amap(20.0, 0.0))
    p2 = format_lnglat(*georef.local_to_amap(20.0, 12.0))

    raw = {
        "status": "1",
        "info": "ok",
        "infocode": "10000",
        "count": "2",
        "route": {
            "origin": p0,
            "destination": p2,
            "paths": [
                {
                    "distance": "32",
                    "cost": {"duration": "28"},
                    "steps": [
                        {
                            "instruction": "乘扶梯上楼",
                            "orientation": "东",
                            "road_name": "商场扶梯",
                            "step_distance": "20",
                            "cost": {"duration": "18", "navi": {"action": "直行", "walk_type": "8", "polyline": f"{p0};{p1}"}},
                        }
                    ],
                },
                {
                    "distance": "34",
                    "cost": {"duration": "30"},
                    "steps": [
                        {
                            "instruction": "沿大学路向东步行20米左转",
                            "orientation": "东",
                            "road_name": "大学路",
                            "step_distance": "20",
                            "cost": {"duration": "16"},
                            "navi": {"action": "左转", "assistant_action": "", "walk_type": "0"},
                            "polyline": f"{p0};{p1}",
                        },
                        {
                            "instruction": "通过人行横道向北步行12米",
                            "orientation": "北",
                            "road_name": "大学路人行横道",
                            "step_distance": "12",
                            "cost": {"duration": "14"},
                            "navi": {"action": "直行", "assistant_action": "通过人行横道", "walk_type": "1"},
                            "polyline": f"{p1};{p2}",
                        },
                    ],
                },
            ],
        },
    }

    safe_routes = parse_walking_response(raw, georef, reject_escalator=True)
    assert len(safe_routes) == 1
    assert safe_routes[0].route_index == 1
    assert safe_routes[0].steps[1].facility == WalkFacility.CROSSWALK

    all_routes = parse_walking_response(raw, georef, reject_escalator=False)
    assert len(all_routes) == 2
    assert all_routes[0].contains_forbidden_facility is True


def test_route_follower_lookahead_and_blocked_failover():
    georef = SHANGHAI_DAXUERD_GEOREF
    a0 = format_lnglat(*georef.local_to_amap(0.0, 0.0))
    a1 = format_lnglat(*georef.local_to_amap(30.0, 0.0))
    a2 = format_lnglat(*georef.local_to_amap(30.0, 10.0))
    b1 = format_lnglat(*georef.local_to_amap(0.0, 10.0))

    raw = {
        "status": "1",
        "info": "ok",
        "infocode": "10000",
        "count": "2",
        "route": {
            "origin": a0,
            "destination": a2,
            "paths": [
                {
                    "distance": "40",
                    "cost": {"duration": "35"},
                    "steps": [
                        {"instruction": "东行30米", "road_name": "非机动车道", "step_distance": "30", "navi": {"walk_type": "0"}, "polyline": f"{a0};{a1}"},
                        {"instruction": "北穿10米", "road_name": "斑马线", "step_distance": "10", "navi": {"walk_type": "1"}, "polyline": f"{a1};{a2}"},
                    ],
                },
                {
                    "distance": "42",
                    "cost": {"duration": "38"},
                    "steps": [
                        {"instruction": "沿人行道绕行", "road_name": "北侧人行道", "step_distance": "42", "navi": {"walk_type": "0"}, "polyline": f"{a0};{b1};{a2}"},
                    ],
                },
            ],
        },
    }
    routes = parse_walking_response(raw, georef)
    follower = RouteFollower(routes, lookahead_m=8.0, step_advance_radius_m=2.0, goal_radius_m=1.5)

    g0 = follower.update((0.0, 0.0))
    assert g0.active_route_index == 0
    assert g0.active_step_idx == 0
    assert abs(g0.subgoal_xy[0] - 8.0) < 0.3
    assert g0.facility == WalkFacility.ROAD

    # Reaching crosswalk boundary advances to step 1 (crosswalk).
    g1 = follower.update((29.0, 0.0))
    assert g1.active_step_idx == 1
    assert g1.facility == WalkFacility.CROSSWALK

    # Blocking primary corridor switches cleanly to Amap alternative route 1.
    switched = follower.mark_blocked((15.0, 0.0), radius_m=3.0)
    assert switched is True
    g_alt = follower.update((0.0, 0.5))
    assert g_alt.active_route_index == 1
    assert g_alt.road_name == "北侧人行道"


def test_amap_client_http_roundtrip():
    georef = SHANGHAI_DAXUERD_GEOREF
    p0 = format_lnglat(*georef.local_to_amap(10.0, -4.5))
    p1 = format_lnglat(*georef.local_to_amap(50.0, -4.5))

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args) -> None:
            return

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            qs = parse_qs(parsed.query)
            if parsed.path == "/v5/place/text":
                body = {
                    "status": "1",
                    "info": "OK",
                    "infocode": "10000",
                    "count": "1",
                    "pois": [
                        {"id": "B0TEST01", "name": "乐乐茶(大学路店)", "address": "大学路76号", "location": p1, "type": "餐饮服务"}
                    ],
                }
            elif parsed.path == "/v5/direction/walking":
                assert "polyline" in qs.get("show_fields", [""])[0]
                body = {
                    "status": "1",
                    "info": "ok",
                    "infocode": "10000",
                    "count": "1",
                    "route": {
                        "origin": p0,
                        "destination": p1,
                        "paths": [
                            {
                                "distance": "40",
                                "cost": {"duration": "32"},
                                "steps": [
                                    {
                                        "instruction": "向东步行40米",
                                        "orientation": "东",
                                        "road_name": "大学路",
                                        "step_distance": "40",
                                        "cost": {"duration": "32"},
                                        "navi": {"action": "直行", "assistant_action": "", "walk_type": "0"},
                                        "polyline": f"{p0};{p1}",
                                    }
                                ],
                            }
                        ],
                    },
                }
            elif parsed.path == "/v3/geocode/regeo":
                body = {
                    "status": "1",
                    "info": "OK",
                    "infocode": "10000",
                    "regeocode": {
                        "formatted_address": "上海市杨浦区大学路76号",
                        "roads": [{"name": "大学路", "distance": "4.5", "direction": "北"}],
                        "roadinters": [{"first_name": "大学路", "second_name": "智星路", "distance": "28.0"}],
                    },
                }
            else:
                body = {"status": "0", "info": "NOT_FOUND", "infocode": "20000"}
            raw = json.dumps(body).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        client = AmapRouteClient(base_url=f"http://127.0.0.1:{port}", api_key="test_key", georef=georef)
        pois = client.search_poi("乐乐茶")
        assert len(pois) == 1 and pois[0].poi_id == "B0TEST01"
        assert math.hypot(pois[0].local_xy[0] - 50.0, pois[0].local_xy[1] - (-4.5)) < 0.2

        routes = client.plan_walking((10.0, -4.5), pois[0].local_xy, destination_id=pois[0].poi_id)
        assert len(routes) == 1 and routes[0].distance_m == pytest.approx(40.0)

        regeo = client.regeo((50.0, -4.5))
        assert "大学路" in regeo.formatted_address
        assert regeo.roads[0]["name"] == "大学路"

        with pytest.raises(AmapAPIError):
            client._get_json("/v5/unknown", {})
    finally:
        server.shutdown()
        server.server_close()
