"""Tests for Navigent P1 visited-node memory, Uniform-K history, and route review."""

from __future__ import annotations

import asyncio
import json

import numpy as np

from decision.modules.semantic_planner import SemanticPlannerModule
from decision.semantic_navigation.route_review import (
    RouteReviewVerdict,
    fallback_route_review,
    parse_route_review,
    route_review_messages,
    select_uniform_history,
)
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from decision.semantic_navigation.visual_grounding import (
    VisualSearchCandidate,
    visual_search_messages,
)
from decision.semantic_navigation.world_interface import WorldInterface
from decision.tasks.world_tools import AgentWorldToolAdapter
from runtime.msgs.geometry import PoseStamped


def test_visited_nodes_spacing_floors():
    mem = OnlineSceneMemory()
    mem.record_pose(0.0, 0.0, 0.0, 0.0)
    mem.record_pose(1.2, 0.0, 0.0, 0.0)
    assert len(mem.visited_nodes) == 1

    mem.record_pose(3.0, 0.0, 0.0, 0.0)
    mem.record_pose(6.0, 0.0, 0.0, 0.0)
    assert [n.node_id for n in mem.visited_nodes] == [0, 1, 2]
    assert mem.current_node_id == 2

    # Same XY on an upper floor must allocate a distinct floor node.
    mem.record_pose(0.0, 0.0, 1.5, 0.0)
    assert len(mem.visited_nodes) == 4
    assert mem.current_node_id == 3

    # Returning to floor-0 start increments visits instead of duplicating node 0.
    mem.record_pose(0.2, 0.1, 0.0, 0.0)
    assert mem.get_visited_node(0).visits == 2

    assert mem.mark_branch_rejected(1, "east_hall_dead_end") is True
    assert mem.mark_branch_rejected(99, "bad") is False
    table = mem.visited_node_table((0.2, 0.1, 0.0, 0.0))
    n1 = next(row for row in table if row["node_id"] == 1)
    assert n1["rejected_branches"] == ["east_hall_dead_end"]
    assert n1["return_walked_m"] > 3.0

    restored = OnlineSceneMemory.from_dict(mem.to_dict())
    assert len(restored.visited_nodes) == 4
    assert restored.get_visited_node(1).rejected_branches == ["east_hall_dead_end"]


def test_uniform_history_spacing():
    assert select_uniform_history(range(16), 4) == [0, 5, 10, 15]
    assert select_uniform_history(range(9), 4) == [0, 2, 5, 8]
    assert select_uniform_history(range(16), 4, key_indices=(0, 4, 4)) == [0, 4, 10, 15]
    assert select_uniform_history(range(16), 4, key_indices=(11,)) == [0, 5, 11, 15]
    assert select_uniform_history(range(16), 1) == [15]


def test_uniform_history_keeps_start():
    seq = list(range(10))
    picked = select_uniform_history(seq, max_frames=4, key_indices=(3,))
    assert len(picked) == 4
    assert picked == sorted(picked)
    assert picked[0] == 0 and picked[-1] == 9
    assert 3 in picked

    mem = OnlineSceneMemory()
    img = np.full((32, 32, 3), 80, dtype=np.uint8)
    for step in range(10):
        mem.record_snapshot(img, x=float(step * 2.6), y=0.0, z=0.0, yaw=0.0, labels=("chair",))
    snaps = mem.select_history_snapshots(max_frames=4, key_snapshot_ids=("snap_05",))
    ids = [s.snapshot_id for s in snaps]
    assert ids[0] == "snap_01"
    assert ids[-1] == "snap_10"
    assert "snap_05" in ids
    assert len(ids) == 4

    import cv2

    ok, buf = cv2.imencode(".jpg", img)
    assert ok
    import base64

    b64 = base64.b64encode(buf.tobytes()).decode("ascii")
    history = [(i + 1, b64, f"view_{i + 1}") for i in range(8)]
    cands = [VisualSearchCandidate("A", 2.0, 0.0, 0.0, 0.0, 2.0, 20, 40.0, 0.0, "E")]
    msgs = visual_search_messages("find sofa", img, cands, (0.0, 0.0, 0.0, 0.0), history_frames=history)
    texts = [item["text"] for item in msgs[1]["content"] if item["type"] == "text"]
    assert any("Previous step 1" in t for t in texts)
    assert any("Previous step 8" in t for t in texts)
    assert sum(1 for t in texts if t.startswith("Previous step ")) == 4


def test_world_backtrack_tool():
    mem = OnlineSceneMemory()
    img = np.full((32, 32, 3), 90, dtype=np.uint8)
    mem.record_snapshot(img, x=0.0, y=0.0, z=0.0, yaw=0.0, labels=("doorway",))
    mem.record_snapshot(img, x=3.2, y=1.0, z=0.0, yaw=0.5, labels=("table",))
    mem.record_pose(6.5, 1.0, 0.0, 0.0)

    wi = WorldInterface(lambda: mem)
    world_data = wi.query_world((6.5, 1.0, 0.0, 0.0))
    assert len(world_data["visited_nodes"]) == 3
    topdown, _ = wi.render_topdown((6.5, 1.0, 0.0, 0.0))
    assert topdown.shape == (512, 512, 3)

    class _PlannerStub:
        world_memory = mem

    class _BackendsStub:
        @staticmethod
        def get(key: str):
            return _PlannerStub() if key == "SemanticPlannerModule" else None

    class _AgentStub:
        _backends = _BackendsStub()
        _robot_pos = (6.5, 1.0, 0.0)
        _current_robot_pose = PoseStamped()

    calls: list[dict[str, float]] = []

    async def _nav(x: float, y: float, yaw_deg: float = 0.0, z: float | None = None) -> str:
        calls.append({"x": x, "y": y, "z": float(z or 0.0), "yaw_deg": yaw_deg})
        return json.dumps({"accepted": True})

    adapter = AgentWorldToolAdapter(_AgentStub())
    handlers = adapter.handlers(run=None, navigate_fn=_nav)
    res = json.loads(asyncio.run(handlers["backtrack_to_node"](0, rejected_branch="right_corridor", reason="dead_end")))
    assert res["accepted"] is True
    assert res["backtrack_node_id"] == 0
    assert calls == [{"x": 0.0, "y": 0.0, "z": 0.0, "yaw_deg": 0.0}]
    assert mem.get_visited_node(0).rejected_branches == ["right_corridor"]

    missing = json.loads(asyncio.run(handlers["backtrack_to_node"](99)))
    assert missing["accepted"] is False
    assert missing["reason"] == "visited_node_not_found"


def test_parse_route_review_contract():
    valid_json = json.dumps({
        "decision": "backtrack",
        "evidence": "Snapshot snap_01 shows open door before hallway.",
        "snapshot_ids": ["snap_01", "snap_04"],
        "return_node_id": 0,
        "next_check": "Inspect north doorway at N0.",
        "prediction_errors": ["east hallway ended in wall"],
        "stage_progress": "returning to N0",
    })
    parsed = parse_route_review(valid_json, supplied_snapshot_ids=("snap_01", "snap_04"), valid_node_ids=(0, 1))
    assert parsed is not None
    assert parsed.decision == "backtrack" and parsed.return_node_id == 0

    bad_snap = valid_json.replace("snap_04", "snap_99")
    assert parse_route_review(bad_snap, supplied_snapshot_ids=("snap_01", "snap_04"), valid_node_ids=(0, 1)) is None

    no_err = json.dumps({
        "decision": "backtrack",
        "evidence": "missed door",
        "snapshot_ids": ["snap_01"],
        "return_node_id": 0,
        "next_check": "re-check N0",
        "prediction_errors": [],
        "stage_progress": "back",
    })
    assert parse_route_review(no_err, supplied_snapshot_ids=("snap_01",), valid_node_ids=(0,)) is None

    bad_non_bt = json.dumps({
        "decision": "continue",
        "evidence": "hallway clear",
        "snapshot_ids": ["snap_01"],
        "return_node_id": 0,
        "next_check": "keep moving",
        "prediction_errors": [],
        "stage_progress": "forward",
    })
    assert parse_route_review(bad_non_bt, supplied_snapshot_ids=("snap_01",), valid_node_ids=(0,)) is None

    mem = OnlineSceneMemory()
    img = np.full((32, 32, 3), 70, dtype=np.uint8)
    mem.record_snapshot(img, 0.0, 0.0, 0.0, 0.0, labels=("doorway",))
    snaps = mem.snapshots
    msgs = route_review_messages(
        "find chair",
        "loop_suspected",
        robot_pose=(3.0, 0.0, 0.0, 0.0),
        displacement_m=3.0,
        delta_z_m=0.0,
        visited_nodes=mem.visited_node_table((3.0, 0.0, 0.0, 0.0)),
        snapshots=snaps,
        live_bgr=img,
    )
    assert len(msgs) == 2 and any(p["type"] == "image_url" for p in msgs[1]["content"])

    fb_bt = fallback_route_review(
        "loop_suspected",
        failure_count=1,
        visited_nodes=[{"node_id": 0, "snapshot_id": "snap_01", "rejected_branches": []}, {"node_id": 1}],
        current_node_id=1,
    )
    assert fb_bt.decision == "backtrack" and fb_bt.return_node_id == 0
    assert fallback_route_review("nav_failed", failure_count=3, visited_nodes=[]).decision == "execution_blocked"


def test_planner_recovery_backtracks():
    planner = SemanticPlannerModule()
    planner._scene_memory.record_pose(1.0, 2.0, 0.0, 0.0, snapshot_id="snap_01")
    planner._scene_memory.record_pose(4.5, 2.0, 0.0, 0.0, snapshot_id="snap_02")
    planner._current_instruction = "find chair"

    dispatched: list[tuple[float, float, float, str]] = []

    def _capture_goal(pose, *, instruction="", purpose="goal"):
        dispatched.append((pose.x, pose.y, pose.z, purpose))
        return None

    planner._dispatch_navigation_goal = _capture_goal
    planner._dispatch_route_review(
        RouteReviewVerdict(
            decision="backtrack",
            evidence="wall ahead; N0 had hallway",
            snapshot_ids=("snap_01",),
            return_node_id=0,
            next_check="check north hall",
            prediction_errors=("south branch blocked",),
            stage_progress="backtrack",
        )
    )
    assert dispatched == [(1.0, 2.0, 0.0, "search")]
    assert planner._scene_memory.get_visited_node(0).rejected_branches == ["south branch blocked"]
    assert planner.health()["semantic_planner"]["route_reviews"] == 1

    recoveries: list[str] = []
    planner._dispatch_recovery = recoveries.append
    planner._dispatch_route_review(
        RouteReviewVerdict("inspect_required", "unclear sign", ("snap_02",), None, "zoom doorway")
    )
    assert recoveries[-1] == "expand_search"
    assert any("zoom doorway" in n for n in planner._critic_notes)

    planner._dispatch_route_review(
        RouteReviewVerdict("execution_blocked", "all doors locked", ("snap_01",), None, "stop")
    )
    assert recoveries[-1] == "abort"
