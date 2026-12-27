"""Tests for ground-projected candidate trajectories and execution corridors."""

from __future__ import annotations

import math

import numpy as np

from decision.semantic_navigation.agentic_harness import (
    LocalNavigationScout,
    annotate_scout_frame,
    camera_pose_from_robot,
    draw_execution_corridor,
    extract_navigable_trajectories,
    project_world_points,
)


def _pinhole_k(w: int = 320, h: int = 240, fov_deg: float = 60.0) -> np.ndarray:
    f = (0.5 * w) / math.tan(math.radians(fov_deg * 0.5))
    return np.array(
        [[f, 0.0, 0.5 * (w - 1)], [0.0, f, 0.5 * (h - 1)], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )


# Central depth obstacle truncates the straight arc while side curves extend past it and rank higher.
def test_arc_avoids_obstacle_depth() -> None:
    h, w = 240, 320
    k = _pinhole_k(w, h)
    cam_t = camera_pose_from_robot((0.0, 0.0, 0.0, 0.0), cam_offset=(0.30, 0.0, 0.45), pitch_rad=-0.12)
    depth = np.full((h, w), 5.0, dtype=np.float32)
    # Narrow central pillar ~1.1 m ahead of the camera blocking straight rollout (kappa=0).
    depth[85:220, 145:175] = 0.85

    arcs = extract_navigable_trajectories(
        depth,
        k,
        cam_t,
        robot_xy=(0.0, 0.0),
        robot_yaw=0.0,
        robot_z=0.0,
        ground_z=0.02,
    )
    assert len(arcs) >= 3
    by_k = {round(a["curvature"], 2): a for a in arcs}
    assert 0.0 in by_k
    assert by_k[0.0]["blocked_by_obstacle"] is True
    assert by_k[0.0]["arc_length_m"] < 1.2
    assert arcs[0]["marker"] == 1 and abs(arcs[0]["curvature"]) > 0.0
    assert arcs[0]["arc_length_m"] > by_k[0.0]["arc_length_m"] + 0.5
    assert len(arcs[0]["polyline_uv"]) >= 2
    assert len(arcs[0]["polyline_xyz"]) >= 2


# Occupancy walls trigger interactable push extensions below free detours and taboo demotes arcs to blocked.
def test_arc_occ_grid_and_interact() -> None:
    h, w = 240, 320
    k = _pinhole_k(w, h)
    cam_t = camera_pose_from_robot((0.0, 0.0, 0.0, 0.0), cam_offset=(0.30, 0.0, 0.45), pitch_rad=-0.12)
    depth = np.full((h, w), 6.0, dtype=np.float32)
    # Occupied door block across x in [1.8, 2.2], y in [-0.4, 0.4] at 0.20 m/cell.
    occ = np.zeros((30, 30), dtype=np.int8)
    occ[13:17, 9:11] = 100

    arcs = extract_navigable_trajectories(
        depth,
        k,
        cam_t,
        robot_xy=(0.0, 0.0),
        robot_yaw=0.0,
        occ_grid=occ,
        occ_origin_xy=(0.0, -3.0),
        occ_res_m=0.20,
        interactable_fn=lambda x, y: 1.6 <= x <= 2.4 and abs(y) <= 0.6,
        taboo_penalty_fn=lambda gx, gy: -0.45 if gy < -0.5 else 0.0,
    )
    by_k = {round(a["curvature"], 2): a for a in arcs}
    assert by_k[0.0]["interactable"] is True
    assert by_k[0.0]["mode"] == "interact"
    assert len(by_k[0.0]["interact_uv"]) >= 2

    # Free left detour outranks interactable straight push path (selective interaction).
    assert arcs[0]["mode"] == "free" and arcs[0]["goal_xy"][1] > 0.0
    taboo_arcs = [a for a in arcs if a["goal_xy"][1] < -0.5]
    assert taboo_arcs and all(a["mode"] == "blocked" for a in taboo_arcs)

    vis = annotate_scout_frame(np.zeros((h, w, 3), dtype=np.uint8), arcs, K=k, cam_to_world=cam_t)
    # Orange (25, 145, 250) badge for interactable arc and red (45, 55, 225) for taboo arc.
    assert bool(np.any((vis[:, :, 0] == 25) & (vis[:, :, 1] == 145) & (vis[:, :, 2] == 250)))
    assert bool(np.any((vis[:, :, 0] == 45) & (vis[:, :, 1] == 55) & (vis[:, :, 2] == 225)))


# Execution corridor clips waypoints behind the camera against z_near and draws cleanly on lower frame.
def test_corridor_near_plane_clip() -> None:
    h, w = 240, 320
    k = _pinhole_k(w, h)
    cam_t = camera_pose_from_robot((0.0, 0.0, 0.0, 0.0), cam_offset=(0.30, 0.0, 0.42), pitch_rad=-0.10)
    path = [(-0.5, 0.0, 0.02), (0.2, 0.0, 0.02), (1.5, 0.0, 0.02), (3.5, 0.25, 0.02)]

    uvs = project_world_points(path, k, cam_t, z_near=0.20, img_shape=(h, w))
    assert len(uvs) >= 2
    assert all(-2 * w <= u <= 3 * w and -2 * h <= v <= 3 * h for u, v in uvs)

    base = np.zeros((h, w, 3), dtype=np.uint8)
    vis = draw_execution_corridor(base, path, k, cam_t, ground_z=0.02)
    assert np.count_nonzero(base) == 0
    lower_diff = int(np.count_nonzero(vis[h // 2 :, :, :]))
    assert lower_diff > 500


# ScoutNav trajectory mode emits curved markers on think ticks and cyan corridor on cruise ticks.
def test_scout_trajectory_mode_compat() -> None:
    h, w = 240, 320
    k = _pinhole_k(w, h)
    cam_t = camera_pose_from_robot((0.0, 0.0, 0.0, 0.0), cam_offset=(0.30, 0.0, 0.42), pitch_rad=-0.10)
    depth = np.full((h, w), 4.5, dtype=np.float32)
    bgr = np.zeros((h, w, 3), dtype=np.uint8)
    corridor = [(0.0, 0.0), (1.2, 0.0), (2.5, 0.1), (3.8, 0.2)]

    scout = LocalNavigationScout(min_think_interval_s=2.0, max_think_interval_s=20.0)
    p0 = scout.observe(
        bgr,
        depth,
        k,
        cam_t,
        robot_xy=(0.0, 0.0),
        robot_yaw=0.0,
        ts=1.0,
        use_trajectories=True,
        corridor_xyz=corridor,
    )
    assert p0.should_think is True and p0.annotated_bgr is not None
    m1 = scout.resolve_marker(1)
    assert m1 is not None and "polyline_uv" in m1 and "mode" in m1

    p1 = scout.observe(
        bgr,
        depth,
        k,
        cam_t,
        robot_xy=(0.5, 0.0),
        robot_yaw=0.0,
        ts=1.5,
        use_trajectories=True,
        corridor_xyz=corridor,
    )
    assert p1.should_think is False
    assert p1.annotated_bgr is not None and int(np.count_nonzero(p1.annotated_bgr)) > 500

    # Legacy point mode keeps cruise annotated_bgr as None.
    legacy = LocalNavigationScout(min_think_interval_s=2.0, max_think_interval_s=20.0)
    _ = legacy.observe(bgr, depth, k, cam_t, robot_xy=(0.0, 0.0), ts=1.0)
    l1 = legacy.observe(bgr, depth, k, cam_t, robot_xy=(0.5, 0.0), ts=1.5)
    assert l1.should_think is False and l1.annotated_bgr is None
