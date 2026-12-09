"""Unit tests for the AI2-THOR / ProcTHOR benchmark bridge without Simulator runtime deps."""

from __future__ import annotations

import math

import numpy as np
from sim.evaluation.ai2thor.bridge import (
    AI2ThorNavCommands,
    MotionStepper,
    ObjectNavEvaluator,
    OnlineDepthMap,
    ai2thor_intrinsics,
    ai2thor_map_from_camera,
    compute_spl,
    map_to_unity,
    unity_to_map,
    unity_yaw_to_map,
)

from decision.semantic_navigation.visual_grounding import (
    project_target_to_bbox,
    project_visual_point_to_target,
)
from runtime.msgs.nav import NavigationGoalState


def test_unity_map_and_camera_roundtrip():
    assert unity_to_map({"x": 1.5, "y": 0.9, "z": 3.2}) == (3.2, -1.5, 0.9)
    assert map_to_unity(3.2, -1.5, 0.9) == (1.5, 0.9, 3.2)
    assert math.isclose(unity_yaw_to_map(90.0), -math.pi / 2.0, abs_tol=1e-6)

    w, h = 640, 480
    intrinsics = ai2thor_intrinsics(w, h, 79.0)
    cam_pt = np.array([0.3, -0.75, 2.5, 1.0], dtype=np.float64)
    u_px = intrinsics.fx * cam_pt[0] / cam_pt[2] + intrinsics.cx
    v_px = intrinsics.fy * cam_pt[1] / cam_pt[2] + intrinsics.cy
    u_norm = u_px / (w - 1) * 1000.0
    v_norm = v_px / (h - 1) * 1000.0
    depth = np.full((h, w), float(cam_pt[2]), dtype=np.float32)

    cam_pos = {"x": -2.4, "y": 0.87, "z": 1.8}
    for rot_y in (0.0, 90.0, 180.0, 270.0):
        for horizon in (0.0, 15.0, 30.0):
            mat = ai2thor_map_from_camera(cam_pos, rot_y, horizon)
            world_pt = tuple(float(v) for v in (mat @ cam_pt)[:3])
            bbox = project_target_to_bbox(world_pt, mat, intrinsics, half_extent_m=0.35)
            assert bbox is not None
            assert bbox[0] <= int(round(u_px)) <= bbox[2]
            assert bbox[1] <= int(round(v_px)) <= bbox[3]

            grounded = project_visual_point_to_target(
                u_norm,
                v_norm,
                depth,
                intrinsics,
                mat,
                object_id="roundtrip",
                label="chair",
                min_z=None,
                max_z=None,
            )
            assert grounded is not None
            assert math.dist(grounded[0].position, world_pt) < 0.02


def test_online_depth_map_frontiers():
    w, h = 640, 480
    intrinsics = ai2thor_intrinsics(w, h, 79.0)
    mat = ai2thor_map_from_camera({"x": 0.0, "y": 0.87, "z": 0.0}, 0.0, 0.0)
    depth = np.full((h, w), 2.0, dtype=np.float32)
    depth[100:380, 220:420] = 6.5

    dmap = OnlineDepthMap(resolution=0.20, half_extent_m=12.0)
    dmap.integrate_depth(depth, intrinsics, mat, (0.0, 0.0), max_range=4.5)

    cands = dmap.extract_frontiers((0.0, 0.0), 0.0, 0.87)
    assert len(cands) >= 1
    assert any(c["x"] > 1.2 and c["visible_cells"] >= 1 and c["score"] > 0 for c in cands)

    cmds = AI2ThorNavCommands(depth_map=dmap, pose_provider=lambda: (0.0, 0.0, 0.87, 0.0))
    resp = cmds.query_semantic_views(
        boot_id="b",
        map_id="",
        map_content_epoch=0,
        frame_id="map",
        frame_epoch=2,
    )
    assert resp["available"] is True
    assert resp["frame_epoch"] == 2
    assert len(resp["candidates"]) >= 1

    prev = cmds.preview_plan(cands[0]["x"], cands[0]["y"], 0.87)
    assert prev["feasible"] is True
    assert len(prev["path"]) >= 1

    rec = cmds.send_goal(cands[0]["x"], cands[0]["y"], 0.87, cands[0]["yaw"], task_id="t1", request_id="r1")
    assert rec.accepted is True
    assert cmds.active_goal is not None
    crec = cmds.cancel_task("t1", "stop", request_id="r2")
    assert crec.accepted is True
    assert cmds.active_goal is None


def test_objectnav_spl_metrics():
    reachable = [{"x": 0.0, "y": 0.0, "z": round(i * 0.25, 2)} for i in range(13)]
    objects = [{"objectId": "Bed|1", "objectType": "Bed", "position": {"x": 0.0, "y": 0.3, "z": 3.0}, "visible": True}]
    evaluator = ObjectNavEvaluator(reachable, objects, "Bed", {"x": 0.0, "y": 0.0, "z": 0.0})
    assert math.isclose(evaluator.l_star_1_5, 1.5, abs_tol=0.05)

    optimal = evaluator.score_episode(
        found_verified=True,
        final_pos_unity={"x": 0.0, "y": 0.0, "z": 2.0},
        path_length_m=1.5,
        instance_detections_2d={"Bed|1": [10, 10, 100, 100]},
    )
    assert optimal["success_1_5m"] is True
    assert optimal["success_1_0m"] is True
    assert optimal["target_visible_at_stop"] is True
    assert math.isclose(optimal["spl_1_5m"], 1.0, abs_tol=0.05)

    detour = evaluator.score_episode(
        found_verified=True,
        final_pos_unity={"x": 0.0, "y": 0.0, "z": 2.0},
        path_length_m=3.0,
    )
    assert detour["success_1_5m"] is True
    assert math.isclose(detour["spl_1_5m"], 0.5, abs_tol=0.02)

    failed = evaluator.score_episode(
        found_verified=False,
        final_pos_unity={"x": 0.0, "y": 0.0, "z": 2.0},
        path_length_m=2.0,
    )
    assert failed["success_1_5m"] is False
    assert failed["spl_1_5m"] == 0.0
    assert compute_spl(False, 2.0, 2.0) == 0.0


def test_semantic_value_map_guides_frontiers():
    w, h = 640, 480
    intrinsics = ai2thor_intrinsics(w, h, 79.0)
    dmap = OnlineDepthMap(resolution=0.20, half_extent_m=12.0)

    # Surround robot with walls except open doorway left (+Y, rot_y=270) and right (-Y, rot_y=90).
    for rot_y in (0.0, 180.0):
        depth_wall = np.full((h, w), 1.8, dtype=np.float32)
        dmap.integrate_depth(depth_wall, intrinsics, ai2thor_map_from_camera({"x": 0.0, "y": 0.87, "z": 0.0}, rot_y, 0.0), (0.0, 0.0), max_range=5.5)

    depth_open = np.full((h, w), 1.8, dtype=np.float32)
    depth_open[100:380, 220:420] = 6.5

    mat_left = ai2thor_map_from_camera({"x": 0.0, "y": 0.87, "z": 0.0}, 270.0, 0.0)
    dmap.integrate_depth(depth_open, intrinsics, mat_left, (0.0, 0.0), max_range=5.5)
    dmap.update_semantic_value((0.92, 0.92, 0.92), intrinsics, mat_left, depth_open, (0.0, 0.0), max_range=5.5)

    mat_right = ai2thor_map_from_camera({"x": 0.0, "y": 0.87, "z": 0.0}, 90.0, 0.0)
    dmap.integrate_depth(depth_open, intrinsics, mat_right, (0.0, 0.0), max_range=5.5)
    dmap.update_semantic_value((0.08, 0.08, 0.08), intrinsics, mat_right, depth_open, (0.0, 0.0), max_range=5.5)

    cands = dmap.extract_frontiers((0.0, 0.0), 0.0, 0.87)
    assert len(cands) >= 2
    assert cands[0]["y"] > 1.0
    assert cands[0]["semantic_value"] > cands[-1]["semantic_value"]


def test_fast_vision_open_vocab_prompts():
    from scripts.fast_vision_server import _build_clip_prompts

    for inst in ("find the bed", "find the toilet", "find the houseplant", "find the sofa", "find the microwave"):
        pos, neg, classes = _build_clip_prompts(inst)
        joined = " ".join([*pos, *neg, *classes]).lower()
        assert "shipping container" not in joined
        assert "container" not in joined
        assert "barrel" not in joined
    assert "bed" in _build_clip_prompts("find the bed")[2]
    assert "toilet" in _build_clip_prompts("find the toilet")[2]
    assert "microwave" in _build_clip_prompts("find the microwave")[2]


def test_depth_map_ignores_window_rays():
    w, h = 640, 480
    intrinsics = ai2thor_intrinsics(w, h, 79.0)
    mat = ai2thor_map_from_camera({"x": 0.0, "y": 0.87, "z": 0.0}, 0.0, 0.0)
    depth = np.full((h, w), 2.0, dtype=np.float32)
    depth[:180, :] = 6.5

    dmap = OnlineDepthMap(resolution=0.20, half_extent_m=12.0)
    dmap.integrate_depth(depth, intrinsics, mat, (0.0, 0.0), max_range=5.5)

    fx_front, fy_front = dmap.world_to_cell(1.0, 0.0)
    assert dmap.grid[fy_front, fx_front] == 1
    ix_beyond, _ = dmap.world_to_cell(2.6, 0.0)
    assert int(np.count_nonzero(dmap.grid[:, ix_beyond:] == 1)) == 0


def test_motion_stepper_arrives_near_blocked_target():
    from types import SimpleNamespace

    class _StubCtrl:
        def step(self, **kwargs):
            return SimpleNamespace(
                metadata={
                    "agent": {"position": {"x": 0.0, "y": 0.0, "z": 0.0}, "rotation": {"x": 0.0, "y": 0.0, "z": 0.0}},
                    "lastActionSuccess": False,
                }
            )

    ctrl = _StubCtrl()
    ev = ctrl.step(action="Pass")
    dmap = OnlineDepthMap(resolution=0.20, half_extent_m=12.0)
    dmap.mark_blocked(0.50, 0.0)
    stepper = MotionStepper(rotate_deg=30.0)

    _, state, reason, action = stepper.step(
        ctrl,
        ev,
        dmap,
        {"task_id": "t-near", "request_id": "r-near", "x": 0.50, "y": 0.0, "yaw": 0.0},
    )
    assert state == int(NavigationGoalState.REACHED)
    assert reason == "goal_reached_near_obstacle"
    assert action == "Arrive"

    dmap.mark_blocked(1.20, 0.0)
    _, far_state, far_reason, _ = stepper.step(
        ctrl,
        ev,
        dmap,
        {"task_id": "t-far", "request_id": "r-far", "x": 1.20, "y": 0.0, "yaw": 0.0},
    )
    assert far_state == int(NavigationGoalState.FAILED)
    assert far_reason == "no_path"


def test_extract_frontiers_tsp_and_room_prior():
    w, h = 640, 480
    intrinsics = ai2thor_intrinsics(w, h, 79.0)
    dmap = OnlineDepthMap(resolution=0.20, half_extent_m=12.0)

    for rot_y in (0.0, 180.0):
        depth_wall = np.full((h, w), 1.8, dtype=np.float32)
        dmap.integrate_depth(depth_wall, intrinsics, ai2thor_map_from_camera({"x": 0.0, "y": 0.87, "z": 0.0}, rot_y, 0.0), (0.0, 0.0), max_range=5.5)

    depth_open = np.full((h, w), 1.8, dtype=np.float32)
    depth_open[100:380, 220:420] = 6.5
    for rot_y in (270.0, 90.0):
        mat = ai2thor_map_from_camera({"x": 0.0, "y": 0.87, "z": 0.0}, rot_y, 0.0)
        dmap.integrate_depth(depth_open, intrinsics, mat, (0.0, 0.0), max_range=5.5)

    cands = dmap.extract_frontiers(
        (0.0, 0.0),
        0.0,
        0.87,
        room_prior_fn=lambda _x, y: 0.25 if y < 0.0 else -0.25,
    )
    assert len(cands) >= 2
    assert cands[0]["y"] < 0.0
    assert cands[0]["semantic_value"] > cands[-1]["semantic_value"]
