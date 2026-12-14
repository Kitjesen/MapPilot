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


def test_pretty_names_aliases_and_oracle_osr():
    """CamelCase names format cleanly, aliases isolate SideTable, and track_pose computes OSR."""
    from sim.evaluation.ai2thor.bridge import match_object_type
    from sim.evaluation.ai2thor.runner import _pretty_target_name

    assert _pretty_target_name("DiningTable") == "dining table"
    assert _pretty_target_name("GarbageCan") == "garbage can"
    assert _pretty_target_name("DeskLamp") == "desk lamp"
    assert _pretty_target_name("TVStand") == "tv stand"
    assert _pretty_target_name("Fridge") == "refrigerator"

    assert match_object_type("SideTable", "DiningTable") is False
    assert match_object_type("TrashCan", "GarbageCan") is True

    reachable = [{"x": 0.0, "y": 0.0, "z": round(i * 0.25, 2)} for i in range(17)]
    objects = [{"objectId": "Bed|1", "objectType": "Bed", "position": {"x": 0.0, "y": 0.3, "z": 3.0}, "visible": True}]
    evaluator = ObjectNavEvaluator(reachable, objects, "Bed", {"x": 0.0, "y": 0.0, "z": 0.0})
    evaluator.track_pose({"x": 0.0, "y": 0.0, "z": 2.1})
    scored = evaluator.score_episode(
        found_verified=False,
        final_pos_unity={"x": 0.0, "y": 0.0, "z": 0.2},
        path_length_m=4.0,
    )
    assert scored["oracle_success_1_5m"] is True
    assert scored["success_1_5m"] is False
    assert scored["min_dist_to_target_m"] <= 1.0


def test_runner_frame_validity_guard():
    """Black frames and NaN depth arrays fail pre-episode Unity health checks."""
    from types import SimpleNamespace

    from sim.evaluation.ai2thor.runner import _frame_is_valid

    black = SimpleNamespace(
        frame=np.zeros((16, 16, 3), dtype=np.uint8),
        depth_frame=np.ones((16, 16), dtype=np.float32) * 2.0,
    )
    nan_depth = SimpleNamespace(
        frame=np.random.default_rng(0).integers(0, 255, size=(16, 16, 3), dtype=np.uint8),
        depth_frame=np.full((16, 16), np.nan, dtype=np.float32),
    )
    good = SimpleNamespace(
        frame=np.random.default_rng(1).integers(0, 255, size=(16, 16, 3), dtype=np.uint8),
        depth_frame=np.full((16, 16), 2.5, dtype=np.float32),
    )
    assert _frame_is_valid(black) is False
    assert _frame_is_valid(nan_depth) is False
    assert _frame_is_valid(good) is True


def test_enclosed_room_fallback_views():
    """Enclosed mapped rooms yield reachable fallback inspection viewpoints."""
    w, h = 640, 480
    intr = ai2thor_intrinsics(w, h, 79.0)
    wall = np.full((h, w), 2.0, dtype=np.float32)
    room = OnlineDepthMap(resolution=0.20, half_extent_m=12.0)
    for ry in (0.0, 90.0, 180.0, 270.0):
        mat = ai2thor_map_from_camera({"x": 0.0, "y": 0.87, "z": 0.0}, ry, 0.0)
        room.integrate_depth(wall, intr, mat, (0.0, 0.0), max_range=5.5)
    cands = room.extract_frontiers((0.0, 0.0), 0.0, 0.87)
    assert len(cands) >= 2
    assert all(room.plan_path((0.0, 0.0), (c["x"], c["y"])) is not None for c in cands)


def test_blocked_streak_lateral_wall():
    """Second consecutive MoveAhead(blocked) widens the obstacle barrier laterally."""
    from types import SimpleNamespace

    class _BlockedCtrl:
        def step(self, **kwargs):
            return SimpleNamespace(
                metadata={
                    "agent": {"position": {"x": 0.0, "y": 0.0, "z": 0.0}, "rotation": {"x": 0.0, "y": 0.0, "z": 0.0}},
                    "lastActionSuccess": False,
                }
            )

    ctrl = _BlockedCtrl()
    ev = ctrl.step(action="Pass")
    dmap = OnlineDepthMap(resolution=0.20, half_extent_m=12.0)
    stepper = MotionStepper(rotate_deg=30.0)
    goal = {"task_id": "t-lat", "request_id": "r-lat", "x": 4.0, "y": 0.0, "yaw": 0.0}

    ev, _, _, act1 = stepper.step(ctrl, ev, dmap, goal)
    assert act1 == "MoveAhead(blocked)"
    ix_mid, iy_mid = dmap.world_to_cell(0.28, 0.0)
    ix_side, iy_side = dmap.world_to_cell(0.28, 0.22)
    assert dmap.grid[iy_mid, ix_mid] == 2
    assert dmap.grid[iy_side, ix_side] == 0

    _ev, _, _, act2 = stepper.step(ctrl, ev, dmap, goal)
    assert act2 == "MoveAhead(blocked)"
    assert dmap.grid[iy_side, ix_side] == 2


# _wait_planner_settle blocks until in-flight planner flags clear and exits cleanly on timeout.
def test_wait_planner_settle_blocks():
    import threading
    import time
    from types import SimpleNamespace

    from sim.evaluation.ai2thor.runner import _wait_planner_settle

    stub = SimpleNamespace(
        _pending_observation=object(),
        _visual_search_preparing=True,
        _visual_search_pending={"midroute": False},
        _search=SimpleNamespace(pending=True),
        _verification=SimpleNamespace(terminal=False, request_id="r1"),
        _fast_vision_pending=True,
    )

    def _clear() -> None:
        time.sleep(0.035)
        stub._pending_observation = None
        stub._visual_search_preparing = False
        stub._visual_search_pending = None
        stub._search.pending = False
        stub._verification.request_id = ""
        stub._fast_vision_pending = False

    t0 = time.monotonic()
    th = threading.Thread(target=_clear, daemon=True)
    th.start()
    _wait_planner_settle(stub, timeout_s=1.0)
    elapsed = time.monotonic() - t0
    assert elapsed >= 0.025
    assert stub._search.pending is False

    stuck = SimpleNamespace(_search=SimpleNamespace(pending=True))
    t1 = time.monotonic()
    _wait_planner_settle(stuck, timeout_s=0.03)
    assert time.monotonic() - t1 < 0.5


# Stationary verification drain completes VERIFYING_TARGET when no motion goal is active.
def test_stationary_verify_drain():
    import threading
    import time
    from types import SimpleNamespace

    from sim.evaluation.ai2thor.runner import _finish_stationary_verify

    class _StubPlanner:
        def __init__(self) -> None:
            self.calls = 0

        def owned_instruction_status(self, _owner_id: str) -> dict[str, object]:
            if self.calls >= 2:
                return {"state": "COMPLETED", "terminal": True}
            return {"state": "VERIFYING_TARGET", "terminal": False}

    class _StubCmd:
        def __init__(self, active_goal: object | None = None) -> None:
            self._lock = threading.Lock()
            self.active_goal = active_goal

    planner = _StubPlanner()
    cmd = _StubCmd(active_goal=None)

    def _deliver() -> None:
        planner.calls += 1

    owned = _finish_stationary_verify(
        planner,
        "o1",
        cmd,
        _deliver,
        settle_timeout_s=0.1,
        deadline=time.monotonic() + 2.0,
    )
    assert owned["state"] == "COMPLETED"
    assert owned["terminal"] is True
    assert planner.calls == 2

    planner_busy = _StubPlanner()
    owned_busy = _finish_stationary_verify(
        planner_busy,
        "o1",
        _StubCmd(active_goal={"task_id": "t1"}),
        lambda: setattr(planner_busy, "calls", planner_busy.calls + 1),
        settle_timeout_s=0.1,
        deadline=time.monotonic() + 2.0,
    )
    assert owned_busy["state"] == "VERIFYING_TARGET"
    assert planner_busy.calls == 0


# Drop < 0.35m in-place frontiers so enclosed rooms fall back to wider viewpoints.
def test_short_frontier_falls_back():
    dmap = OnlineDepthMap(resolution=0.20, half_extent_m=6.0)
    ix0, iy0 = dmap.world_to_cell(0.0, 0.0)
    dmap.grid[iy0 - 6 : iy0 + 7, ix0 - 6 : ix0 + 7] = 2
    dmap.grid[iy0 - 5 : iy0 + 6, ix0 - 5 : ix0 + 6] = 1
    # Trap a single unknown cell directly ahead of the robot so only dist=0 touches unknown.
    dmap.grid[iy0, ix0 + 1] = 0
    dmap.grid[iy0, ix0 + 2] = 2
    dmap.grid[iy0 - 1, ix0 + 1] = 2
    dmap.grid[iy0 + 1, ix0 + 1] = 2

    cands = dmap.extract_frontiers((0.0, 0.0), 0.0, 0.87)
    assert len(cands) >= 1
    assert all(c["route_cost_m"] >= 0.60 for c in cands)
    assert all(math.hypot(c["x"], c["y"]) >= 0.45 for c in cands)


# Cumulative blocked MoveAhead count aborts a persistent unreachable goal even when streak resets.
def test_goal_blocked_total_aborts():
    from types import SimpleNamespace

    class _AlternatingCtrl:
        def __init__(self) -> None:
            self.rot_y = 0.0
            self.moves = 0

        def step(self, **kwargs):
            act = kwargs.get("action", "")
            deg = float(kwargs.get("degrees", 30.0))
            ok = True
            if act == "RotateLeft":
                self.rot_y = (self.rot_y - deg) % 360.0
            elif act == "RotateRight":
                self.rot_y = (self.rot_y + deg) % 360.0
            elif act == "MoveAhead":
                self.moves += 1
                ok = self.moves in (2, 4, 6, 8)
            return SimpleNamespace(
                metadata={
                    "agent": {"position": {"x": 0.0, "y": 0.0, "z": 0.0}, "rotation": {"x": 0.0, "y": self.rot_y, "z": 0.0}},
                    "lastActionSuccess": ok,
                }
            )

    ctrl = _AlternatingCtrl()
    ev = ctrl.step(action="Pass")
    dmap = OnlineDepthMap(resolution=0.20, half_extent_m=12.0)
    stepper = MotionStepper(rotate_deg=30.0)
    goal1 = {"task_id": "t-cap", "request_id": "r-1", "x": 4.0, "y": 0.0, "yaw": 0.0}

    state, reason, act = None, "", ""
    for _ in range(30):
        ev, state, reason, act = stepper.step(ctrl, ev, dmap, goal1)
        if state is not None:
            break
    assert state == int(NavigationGoalState.FAILED)
    assert reason == "motion_blocked"
    assert act == "MoveAhead(blocked)"
    assert stepper._blocked_streak == 1
    assert stepper._goal_blocked_total == 5

    # Switching request_id resets cumulative blocked count so the next goal does not abort immediately.
    ctrl.moves = 0
    goal2 = {"task_id": "t-cap", "request_id": "r-2", "x": 4.0, "y": 0.0, "yaw": 0.0}
    for _ in range(12):
        ev, state, _reason, act = stepper.step(ctrl, ev, dmap, goal2)
        if act == "MoveAhead(blocked)":
            break
    assert state is None
    assert act == "MoveAhead(blocked)"
    assert stepper._goal_blocked_total == 1


# Near-obstacle arrival caps prevent declaring REACHED outside 1.50m target verification envelope.
def test_near_obstacle_radius_cap():
    from types import SimpleNamespace

    class _BlockedCtrl:
        def step(self, **kwargs):
            return SimpleNamespace(
                metadata={
                    "agent": {"position": {"x": 0.0, "y": 0.0, "z": 0.0}, "rotation": {"x": 0.0, "y": 0.0, "z": 0.0}},
                    "lastActionSuccess": False,
                }
            )

    ctrl = _BlockedCtrl()
    ev = ctrl.step(action="Pass")
    dmap1 = OnlineDepthMap(resolution=0.20, half_extent_m=12.0)
    dmap1.mark_blocked(0.75, 0.0)
    stepper1 = MotionStepper(rotate_deg=30.0)
    _, state1, reason1, _ = stepper1.step(
        ctrl,
        ev,
        dmap1,
        {"task_id": "t-cap1", "request_id": "r-cap1", "x": 0.75, "y": 0.0, "yaw": 0.0},
    )
    assert state1 == int(NavigationGoalState.FAILED)
    assert reason1 == "no_path"

    dmap2 = OnlineDepthMap(resolution=0.20, half_extent_m=12.0)
    stepper2 = MotionStepper(rotate_deg=30.0)
    goal2 = {"task_id": "t-cap2", "request_id": "r-cap2", "x": 0.85, "y": 0.0, "yaw": 0.0}
    for _ in range(2):
        ev, state2, reason2, act2 = stepper2.step(ctrl, ev, dmap2, goal2)
        assert state2 is None
        assert reason2 != "goal_reached_near_obstacle"
        assert act2 == "MoveAhead(blocked)"


# All-invalid depth skips footprint writes, while far open-room rays (>= 18.5m) still carve free space.
def test_invalid_and_far_depth_carving():
    from sim.evaluation.ai2thor.bridge import _FREE, _OCCUPIED

    w, h = 640, 480
    intr = ai2thor_intrinsics(w, h, 79.0)
    mat = ai2thor_map_from_camera({"x": 0.0, "y": 0.87, "z": 0.0}, 0.0, 0.0)

    dmap_invalid = OnlineDepthMap(resolution=0.20, half_extent_m=12.0)
    too_near = np.full((h, w), 0.10, dtype=np.float32)
    dmap_invalid.integrate_depth(too_near, intr, mat, (0.0, 0.0), max_range=4.5)
    dmap_invalid.update_semantic_value((0.9, 0.9, 0.9), intr, mat, too_near, (0.0, 0.0), max_range=4.5)
    assert int(np.count_nonzero(dmap_invalid.grid)) == 0
    assert float(dmap_invalid.weight_sum.max()) == 0.0

    dmap_far = OnlineDepthMap(resolution=0.20, half_extent_m=12.0)
    far_open = np.full((h, w), 19.99, dtype=np.float32)
    dmap_far.integrate_depth(far_open, intr, mat, (0.0, 0.0), max_range=4.5)
    assert int(np.count_nonzero(dmap_far.grid == _FREE)) > 5
    assert int(np.count_nonzero(dmap_far.grid == _OCCUPIED)) == 0



