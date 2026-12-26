"""End-to-end tests for 1:1 Amap v5/v3 mock server + Daxue Rd delivery autonomy."""

from __future__ import annotations

import math
import threading
from pathlib import Path

from sim.evaluation.vln_closed_loop.delivery_runner import (
    DAXUERD_XML,
    RoadsideHazard,
    build_daxuerd_delivery_xml,
    run_daxuerd_delivery_mission,
)
from sim.evaluation.vln_closed_loop.evaluator import (
    ClosedLoopEvaluator,
    EpisodeSpec,
    EvalConfig,
    OracleWaypointPolicy,
)
from sim.tools.vln_sim.amap_mock import (
    DAXUERD_GEOREF,
    build_daxuerd_graph,
    create_amap_mock_server,
)
from sim.tools.vln_sim.contracts import CameraModelSpec

from decision.semantic_navigation.route_provider import (
    AmapRouteClient,
    WalkFacility,
)


def _start_mock_amap():
    server = create_amap_mock_server("127.0.0.1", 0, build_daxuerd_graph())
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, f"http://127.0.0.1:{port}"


def test_amap_mock_server_v5_v3_contract():
    server, base_url = _start_mock_amap()
    try:
        client = AmapRouteClient(base_url=base_url, api_key="sim_key", georef=DAXUERD_GEOREF)

        pickup_list = client.search_poi("乐乐茶", region="上海市", city_limit=True)
        dropoff_list = client.search_poi("创智坊2号交付柜", region="上海市", city_limit=True)
        assert pickup_list and pickup_list[0].poi_id == "B0FFDXRD01"
        assert dropoff_list and dropoff_list[0].poi_id == "B0FFDXRD02"

        # Leg 1 must route via the signalized crosswalk (walk_type == "1"), never cutting motor lanes.
        leg1 = client.plan_walking(
            (26.0, -4.50), pickup_list[0].local_xy, destination_id=pickup_list[0].poi_id, alternative_route=3
        )
        assert len(leg1) >= 1
        assert any(s.facility == WalkFacility.CROSSWALK for s in leg1[0].steps)
        for x, y in leg1[0].polyline_xy:
            assert not (abs(y) < 3.45 and not (67.5 <= x <= 74.5)), f"illegal motorway point {(x, y)}"

        # Leg 2 must return >= 2 distinct alternatives (north bike lane vs north sidewalk) + gate passage.
        leg2 = client.plan_walking(
            pickup_list[0].local_xy,
            dropoff_list[0].local_xy,
            destination_id=dropoff_list[0].poi_id,
            alternative_route=3,
        )
        assert len(leg2) >= 2
        assert any(s.facility == WalkFacility.BUILDING_GATE for s in leg2[0].steps)
        assert leg2[0].polyline_xy != leg2[1].polyline_xy

        regeo = client.regeo((71.0, -4.50))
        assert "大学路" in regeo.formatted_address
        assert len(regeo.roads) >= 1 and len(regeo.roadinters) >= 1
    finally:
        server.shutdown()
        server.server_close()


def test_daxuerd_full_delivery_mission_with_reroute_and_signal(tmp_path: Path):
    server, base_url = _start_mock_amap()
    try:
        client = AmapRouteClient(base_url=base_url, api_key="sim_key", georef=DAXUERD_GEOREF)
        report = run_daxuerd_delivery_mission(
            client,
            work_dir=tmp_path / "delivery",
            block_north_sidewalk=True,
            red_light_hold_s=2.5,
            gps_drift_std_m=2.5,
        )
        assert report["mission_success"] is True, report
        assert report["collisions"] == 0
        assert report["motor_lane_violations"] == 0
        assert report["crosswalk_red_wait_steps"] >= 20
        assert report["gate_verified"] is True
        assert report["reroute_count"] >= 1
        assert report["shield_interventions"] >= 1
        assert Path(report["delivery_map_png"]).is_file()
        assert len(report["regeo_logs"]) == 4
    finally:
        server.shutdown()
        server.server_close()


def test_daxuerd_thunder_physics_amap_segment(tmp_path: Path):
    """Real 16-DoF Thunder V4 CTS MoE walking a Daxue Rd Amap bike-lane segment around a roadside obstacle."""
    server, base_url = _start_mock_amap()
    try:
        client = AmapRouteClient(base_url=base_url, api_key="sim_key", georef=DAXUERD_GEOREF)
        routes = client.plan_walking((26.0, -4.50), (30.5, -4.50), alternative_route=1)
        assert routes

        mut_xml = build_daxuerd_delivery_xml(
            DAXUERD_XML,
            tmp_path / "daxuerd_phys.xml",
            [RoadsideHazard("cone_edge", (28.3, -5.00, 0.30), (0.45, 0.45, 0.60))],
        )
        ep = EpisodeSpec(
            episode_id="daxuerd_thunder_amap_seg0",
            world_mjcf=mut_xml,
            instruction=routes[0].steps[0].instruction,
            start_xyzyaw=(26.0, -4.50, 0.0, 0.0),
            goal_xyz=(29.5, -4.50, 0.0),
            expert_waypoints_xyz=tuple((x, y, 0.0) for x, y in routes[0].polyline_xy),
            floor_z_m=0.0,
        )
        cfg = EvalConfig(
            mode="thunder_physics",
            shield_enabled=True,
            max_steps=110,
            success_radius_m=0.95,
            require_policy_stop=False,
            render_obs=False,
            camera=CameraModelSpec(width=160, height=90),
        )
        summary = ClosedLoopEvaluator(cfg).evaluate([ep], OracleWaypointPolicy(stop_radius_m=0.55))
        res = summary.episodes[0]
        assert res.fell is False
        assert res.collision_count == 0
        assert res.success is True, res
        assert math.hypot(res.final_pose_xyzyaw[0] - 29.5, res.final_pose_xyzyaw[1] - (-4.50)) <= 0.95
    finally:
        server.shutdown()
        server.server_close()
