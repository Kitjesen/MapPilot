"""Tests for MJCF->PCD collision sampler and batch 3D OctoPlanner3D client."""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

import numpy as np
import pytest
from sim.tools.vln_sim.contracts import PlannerOptions, PlanQuery, PlanTrajectory
from sim.tools.vln_sim.planner import (
    BatchOctoPlanner,
    compute_tangent_yaws,
    locate_planner_binary,
    pick_block_center,
    resample_path_10hz,
    sample_mjcf_to_pcd,
)

REPO_ROOT = Path(__file__).resolve().parents[3]
OFFICE_MJCF = (
    REPO_ROOT
    / "sim/packages/worlds/office_floor_3000m2/physics/office_floor_3000m2.xml"
)
OFFICE_META = (
    REPO_ROOT / "sim/packages/worlds/office_floor_3000m2/layout_metadata.json"
)


def _read_binary_pcd(path: Path) -> tuple[dict[str, str], np.ndarray]:
    raw = path.read_bytes()
    marker = b"DATA binary\n"
    idx = raw.index(marker)
    header_text = raw[: idx + len(marker)].decode("ascii")
    payload = raw[idx + len(marker) :]
    header: dict[str, str] = {}
    for line in header_text.splitlines():
        if line and not line.startswith("#"):
            parts = line.split(None, 1)
            if len(parts) == 2:
                header[parts[0]] = parts[1]
    pts = np.frombuffer(payload, dtype="<f4").reshape(-1, 3).copy()
    return header, pts


def _write_no_go(path: Path, regions: list[dict[str, object]]) -> Path:
    doc = {"schema": "lingtu.no_go.v1", "frame_id": "map", "regions": regions}
    path.write_text(json.dumps(doc), encoding="utf-8")
    return path


def _path_length(waypoints_xyz: tuple[tuple[float, float, float], ...]) -> float:
    pts = np.asarray(waypoints_xyz, dtype=np.float64)
    return float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())


# Samples plane, boxes, cylinder, capsule, sphere, hfield, mesh, proxy group=4, and visual group=2.
def test_sample_synthetic_primitives(tmp_path: Path):
    xml = """<mujoco model="synthetic_primitives">
  <asset>
    <hfield name="ramp_hf" nrow="4" ncol="5" size="2.0 1.0 0.8 0.2"
            elevation="0 0.25 0.5 0.75 1.0  0 0.25 0.5 0.75 1.0  0 0.25 0.5 0.75 1.0  0 0.25 0.5 0.75 1.0"/>
    <mesh name="prism" vertex="0 0 0  2 0 0  2 2 0  0 2 0  0 0 1  2 0 1  2 2 1  0 2 1"/>
  </asset>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.1" pos="0 0 0" contype="1" conaffinity="1"/>
    <geom name="wall_n" type="box" size="6.0 0.15 1.2" pos="0 5.0 1.2" contype="1" conaffinity="1"/>
    <geom name="pillar" type="cylinder" size="0.4 1.0" pos="-3.0 1.0 1.0" contype="1" conaffinity="1"/>
    <geom name="bollard" type="capsule" size="0.2 0.5" pos="-1.5 -2.0 0.7" contype="1" conaffinity="1"/>
    <geom name="orb" type="sphere" size="0.35" pos="1.5 -2.5 0.35" contype="1" conaffinity="1"/>
    <geom name="hf_geom" type="hfield" hfield="ramp_hf" pos="3.0 2.0 0.0" contype="1" conaffinity="1"/>
    <geom name="mesh_geom" type="mesh" mesh="prism" pos="-4.0 -3.0 0.0" contype="1" conaffinity="1"/>
    <geom name="hidden_proxy" type="box" size="0.5 0.5 0.5" pos="4.0 -3.0 0.5" group="4" contype="1" conaffinity="1"/>
    <geom name="visual_only" type="box" size="1.0 1.0 1.0" pos="25.0 25.0 1.0" group="2" contype="0" conaffinity="0"/>
    <body name="static_fixture" pos="-2.0 3.0 0.0">
      <geom name="fixture_box" type="box" size="0.4 0.4 0.6" pos="0 0 0.6" contype="1" conaffinity="1"/>
    </body>
    <body name="dynamic_robot" pos="30.0 0.0 0.5">
      <freejoint/>
      <geom name="robot_chassis" type="box" size="0.4 0.3 0.1" contype="1" conaffinity="1"/>
    </body>
    <body name="crowd_ped" mocap="true" pos="-30.0 0.0 0.9">
      <geom name="ped_body" type="capsule" size="0.2 0.5" contype="1" conaffinity="1"/>
    </body>
  </worldbody>
</mujoco>
"""
    mjcf = tmp_path / "synth.xml"
    mjcf.write_text(xml, encoding="utf-8")

    pcd_solid = tmp_path / "solid.pcd"
    stats = sample_mjcf_to_pcd(mjcf, pcd_solid, voxel_m=0.10)
    assert stats["num_points"] > 5000
    assert stats["elapsed_ms"] > 0.0
    assert len(stats["bounds_min"]) == 3 and len(stats["bounds_max"]) == 3

    header, pts = _read_binary_pcd(pcd_solid)
    assert header["VERSION"] == "0.7"
    assert header["FIELDS"] == "x y z"
    assert int(header["POINTS"]) == stats["num_points"] == len(pts)

    # Visual-only group=2 geom at (25, 25) and dynamic/mocap bodies at (+/-30, 0) must be skipped.
    assert stats["bounds_min"][0] > -12.0
    assert stats["bounds_max"][0] < 12.0
    assert stats["bounds_max"][1] < 12.0

    # Static child body fixture at (-2.0, 3.0) must be sampled.
    fixture_mask = (
        (np.abs(pts[:, 0] + 2.0) < 0.5)
        & (np.abs(pts[:, 1] - 3.0) < 0.5)
        & (pts[:, 2] > 1.0)
    )
    assert np.any(fixture_mask)

    # Hidden physics proxy (group=4, contype=1) at (4.0, -3.0, 0.5) must be sampled.
    proxy_mask = (
        (np.abs(pts[:, 0] - 4.0) < 0.6)
        & (np.abs(pts[:, 1] + 3.0) < 0.6)
        & (pts[:, 2] > 0.85)
    )
    assert np.any(proxy_mask)

    # Hfield ramp at pos=(3, 2, 0), rx=2, z_top=0.8 must rise from z=0 at x=1 to z=0.8 at x=5.
    hf_high = pts[(np.abs(pts[:, 0] - 5.0) < 0.15) & (np.abs(pts[:, 1] - 2.0) < 0.3)]
    assert hf_high.size > 0
    assert float(hf_high[:, 2].max()) == pytest.approx(0.8, abs=0.08)

    # Including visual group=2 must pick up the geom at (25, 25).
    pcd_vis = tmp_path / "with_vis.pcd"
    stats_vis = sample_mjcf_to_pcd(
        mjcf, pcd_vis, voxel_m=0.10, include_visual_group=True
    )
    assert stats_vis["bounds_max"][0] > 25.0
    assert stats_vis["bounds_max"][1] > 25.0


# Verifies yaw continuity across +/-pi, vertical segment handling, 10 Hz resampling, and block pick.
def test_yaw_resample_and_block_helpers():
    # Straight -X path with a duplicate/vertical step must stay in (-pi, pi] near +pi.
    pts_neg_x = [(3.0, 0.0, 0.0), (2.0, 0.0, 0.0), (2.0, 0.0, 0.3), (0.0, 0.0, 0.3)]
    yaws = compute_tangent_yaws(pts_neg_x)
    assert len(yaws) == len(pts_neg_x)
    for y in yaws:
        assert -math.pi < y <= math.pi
        assert abs(y - math.pi) < 1e-6

    # L-turn path resampled at 10 Hz.
    l_pts = [(0.0, 0.0, 0.45), (4.0, 0.0, 0.45), (4.0, 4.0, 0.45)]
    l_yaws = compute_tangent_yaws(l_pts)
    poses, wz = resample_path_10hz(l_pts, l_yaws, speed_mps=0.8, dt_s=0.1)
    assert len(poses) == len(wz)
    assert len(poses) == 101  # 8.0 m / 0.08 m + 1
    assert poses[0][:3] == pytest.approx((0.0, 0.0, 0.45), abs=1e-6)
    assert poses[-1][:3] == pytest.approx((4.0, 4.0, 0.45), abs=1e-6)
    step_dists = np.linalg.norm(
        np.diff(np.asarray([p[:3] for p in poses]), axis=0), axis=1
    )
    assert float(step_dists.max()) <= 0.08 + 1e-6
    assert any(abs(w) > 0.1 for w in wz)

    traj = PlanTrajectory(
        query_id="q_l",
        ok=True,
        reached_goal=True,
        waypoints_xyz=tuple(l_pts),
        yaws_rad=l_yaws,
    )
    bx, by, bz, byaw = pick_block_center(traj, frac_range=(0.40, 0.60))
    assert (bx, by, bz) == pytest.approx((4.0, 0.0, 0.45), abs=0.5)
    assert -math.pi < byaw <= math.pi


# Plans multiple routes on a synthetic two-corridor MJCF and verifies no_go triggers a clean detour.
def test_batch_corridor_and_detour(tmp_path: Path):
    assert locate_planner_binary().is_file()
    xml = """<mujoco model="dual_corridor">
  <worldbody>
    <geom name="floor" type="box" size="7.0 5.0 0.05" pos="0 0 -0.05" contype="1" conaffinity="1"/>
    <geom name="wall_n" type="box" size="7.0 0.15 1.2" pos="0 5.0 1.2" contype="1" conaffinity="1"/>
    <geom name="wall_s" type="box" size="7.0 0.15 1.2" pos="0 -5.0 1.2" contype="1" conaffinity="1"/>
    <geom name="wall_w" type="box" size="0.15 5.0 1.2" pos="-7.0 0 1.2" contype="1" conaffinity="1"/>
    <geom name="wall_e" type="box" size="0.15 5.0 1.2" pos="7.0 0 1.2" contype="1" conaffinity="1"/>
    <geom name="island" type="box" size="3.0 1.2 1.2" pos="0 0 1.2" contype="1" conaffinity="1"/>
  </worldbody>
</mujoco>
"""
    mjcf = tmp_path / "dual_corridor.xml"
    mjcf.write_text(xml, encoding="utf-8")
    pcd = tmp_path / "map.pcd"
    sample_mjcf_to_pcd(mjcf, pcd, voxel_m=0.10)

    opts = PlannerOptions(
        robot_radius=0.25,
        support_height_m=0.45,
        support_height_tolerance_m=0.15,
        search_resolution_m=0.20,
    )
    queries = [
        PlanQuery("north_pass", (-5.0, 2.8, 0.45), (5.0, 2.8, 0.45)),
        PlanQuery("south_pass", (-5.0, -2.8, 0.45), (5.0, -2.8, 0.45)),
        PlanQuery("diag_nw_se", (-5.0, 3.0, 0.45), (5.0, -3.0, 0.45)),
        PlanQuery("diag_sw_ne", (-5.0, -3.0, 0.45), (5.0, 3.0, 0.45)),
    ]

    with BatchOctoPlanner() as planner:
        base_trajs = planner.plan_batch(pcd, queries, opts)
        assert len(base_trajs) == len(queries)
        for q, t in zip(queries, base_trajs):
            assert t.query_id == q.query_id
            assert t.ok and t.reached_goal and t.verified
            assert len(t.waypoints_xyz) >= 2
            assert len(t.yaws_rad) == len(t.waypoints_xyz)

        # Block the north corridor around the baseline midpoint and verify detour via south corridor.
        north_base = base_trajs[0]
        bx, by, _bz, _byaw = pick_block_center(north_base, frac_range=(0.40, 0.60))
        assert by > 1.2
        _write_no_go(
            tmp_path / "no_go.json",
            [
                {
                    "id": "north_block",
                    "kind": "no_go",
                    "min": [bx - 0.6, 1.0, -0.2],
                    "max": [bx + 0.6, 5.2, 2.0],
                }
            ],
        )

        detour_trajs = planner.plan_batch(pcd, [queries[0]], opts)
        detour = detour_trajs[0]
        assert detour.ok and detour.reached_goal, f"detour failed: {detour.error}"
        assert _path_length(detour.waypoints_xyz) > _path_length(north_base.waypoints_xyz) + 2.0
        # Detour must swing into the south corridor (y < -1.2) and stay clear of the blocker.
        ys = [p[1] for p in detour.waypoints_xyz]
        assert min(ys) < -1.2
        for x, y, _z in detour.waypoints_xyz:
            assert not (bx - 0.6 <= x <= bx + 0.6 and 1.0 <= y <= 5.2)


# End-to-end sampling, 12-route batch planning, and adversarial detour on office_floor_3000m2.
def test_office_floor_3000m2_batch_and_detour(tmp_path: Path):
    assert OFFICE_MJCF.is_file(), f"missing office world: {OFFICE_MJCF}"
    pcd = tmp_path / "office_3000m2.pcd"

    sample_stats = sample_mjcf_to_pcd(OFFICE_MJCF, pcd, voxel_m=0.10)
    assert sample_stats["num_points"] > 100_000
    assert sample_stats["bounds_min"][0] <= 0.5
    assert sample_stats["bounds_max"][0] >= 59.5
    assert sample_stats["bounds_min"][1] <= 0.5
    assert sample_stats["bounds_max"][1] >= 49.5

    meta = json.loads(OFFICE_META.read_text(encoding="utf-8"))
    pois = meta["pois"]
    z_off = 0.45

    def poi_xyz(name: str) -> tuple[float, float, float]:
        x, y, z = pois[name]["xyz"]
        return (float(x), float(y), float(z) + z_off)

    route_pairs = [
        ("r01_lobby_to_boardroom", "lobby_home", "horizon_boardroom"),
        ("r02_lobby_to_cafe", "lobby_home", "cafe_pantry"),
        ("r03_lobby_to_showroom", "lobby_home", "showroom_dock"),
        ("r04_reception_to_bullpen", "reception_plaza", "eng_bullpen"),
        ("r05_cafe_to_design", "cafe_pantry", "design_studio"),
        ("r06_boardroom_to_mailroom", "horizon_boardroom", "mailroom_hub"),
        ("r07_showroom_to_library", "showroom_dock", "exec_library"),
        ("r08_bullpen_to_noc", "eng_bullpen", "noc_ops"),
        ("r09_approach_to_server_ramp", "server_approach", "server_aisle"),
        ("r10_lobby_to_server_ramp", "lobby_home", "server_aisle"),
        ("r11_mailroom_to_cafe", "mailroom_hub", "cafe_pantry"),
        ("r12_nova_to_library", "nova_meeting", "exec_library"),
    ]
    queries = [
        PlanQuery(qid, poi_xyz(src), poi_xyz(dst)) for qid, src, dst in route_pairs
    ]
    opts = PlannerOptions()

    with BatchOctoPlanner() as planner:
        t0 = time.perf_counter()
        trajs = planner.plan_batch(pcd, queries, opts)
        batch_wall_ms = (time.perf_counter() - t0) * 1000.0

        assert len(trajs) == len(queries)
        for q, tr in zip(queries, trajs):
            assert tr.query_id == q.query_id
            assert tr.ok and tr.reached_goal, f"{q.query_id} failed: {tr.error}"
            assert len(tr.waypoints_xyz) >= 2
            assert len(tr.yaws_rad) == len(tr.waypoints_xyz)
            poses_10hz, wz = resample_path_10hz(tr.waypoints_xyz, tr.yaws_rad)
            assert len(poses_10hz) == len(wz) >= 2

        warm_ms = [tr.elapsed_ms for tr in trajs[1:]]
        median_warm_ms = float(np.median(warm_ms))
        print(
            f"\noffice_3000m2: sample={sample_stats['elapsed_ms']:.1f}ms "
            f"pts={sample_stats['num_points']}, "
            f"batch_12={batch_wall_ms:.1f}ms, "
            f"cold_q0={trajs[0].elapsed_ms:.1f}ms, "
            f"warm_median={median_warm_ms:.2f}ms"
        )
        assert median_warm_ms < 250.0

        # Place an adversarial blocker across the midpoint of lobby->showroom (south boulevard)
        # and verify the resident session detours cleanly via north boulevard / bullpen.
        base_route = trajs[2]
        bx, by, _bz, byaw = pick_block_center(base_route, frac_range=(0.40, 0.60))
        # Orient a 4.0 m barrier perpendicular to the route corridor.
        nx, ny = -math.sin(byaw), math.cos(byaw)
        half_x = max(0.7, abs(nx) * 2.2)
        half_y = max(0.7, abs(ny) * 2.2)
        _write_no_go(
            tmp_path / "no_go.json",
            [
                {
                    "id": "boulevard_block",
                    "kind": "no_go",
                    "min": [bx - half_x, by - half_y, -0.2],
                    "max": [bx + half_x, by + half_y, 2.2],
                }
            ],
        )

        detour = planner.plan_batch(pcd, [queries[2]], opts)[0]
        assert detour.ok and detour.reached_goal, f"office detour failed: {detour.error}"
        for x, y, _z in detour.waypoints_xyz:
            assert not (
                bx - half_x <= x <= bx + half_x and by - half_y <= y <= by + half_y
            )
        # Verify the detour genuinely changed the trajectory.
        base_mid = np.asarray(base_route.waypoints_xyz, dtype=np.float64)
        det_pts = np.asarray(detour.waypoints_xyz, dtype=np.float64)
        min_dist_to_block = float(
            np.linalg.norm(det_pts[:, :2] - np.array([bx, by]), axis=1).min()
        )
        assert min_dist_to_block >= 0.7
        assert base_mid.shape != det_pts.shape or not np.allclose(base_mid, det_pts)
