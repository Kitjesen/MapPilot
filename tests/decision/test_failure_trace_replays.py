"""Deterministic offline replays for the six Wave-1 failure traces (#319/#334)."""

from __future__ import annotations

import json
from types import SimpleNamespace

import numpy as np
import pytest
from scripts import fast_vision_server

from decision.modules.agent_planner import AgentPlannerModule, AgentRun
from decision.modules.llm import LLMResponse
from decision.modules.semantic_planner import SemanticPlannerModule
from decision.semantic_navigation.clause_ledger import ClauseLedger
from decision.semantic_navigation.execution import GoalExecution
from decision.semantic_navigation.execution_critic import ExecutionCritic
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.route_review import fallback_route_review
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from decision.semantic_navigation.verification import (
    TargetVerification,
    VerificationSample,
    verification_messages,
)
from decision.semantic_navigation.visual_grounding import VisualSearchCandidate
from decision.tasks.world_tools import AgentWorldToolAdapter
from nav.services.goals import GoalService
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import (
    NavigationCommandKind,
    NavigationCommandReceipt,
    NavigationState,
)
from runtime.msgs.semantic import SceneGraph, SemanticObservation
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat


class _NavCommandsStub:
    """Minimal nav.commands stub supporting preview, search views, and goals."""

    def __init__(self) -> None:
        self.goals: list[dict] = []
        self.view_queries: int = 0

    def preview_plan(self, x: float, y: float, z: float) -> dict:
        return {"feasible": True, "start_valid": True, "frame_id": "map", "path": [{"x": x, "y": y, "z": z}]}

    def query_semantic_views(self, **kwargs) -> dict:
        del kwargs
        self.view_queries += 1
        return {
            "available": True,
            "boot_id": "replay-nav",
            "map_id": "map-a",
            "map_content_epoch": 0,
            "frame_id": "map",
            "frame_epoch": 1,
            "reference_z": 0.5,
            "candidates": [{"x": 3.0, "y": 0.0, "z": 0.6, "yaw": 0.0, "route_cost_m": 2.0, "visible_cells": 24, "score": 30.0}],
        }

    def send_goal(self, x: float, y: float, z: float, yaw: float, *, task_id: str, request_id: str, acceptance_radius_m=None, continue_motion: bool = False):
        self.goals.append({"x": x, "y": y, "z": z, "task_id": task_id})
        return NavigationCommandReceipt(
            accepted=True,
            kind=NavigationCommandKind.GOAL,
            task_id=task_id,
            request_id=request_id,
            reason="",
            endpoint_timestamp_s=100.0,
        )

    def cancel_task(self, task_id: str, reason: str, *, request_id: str):
        return NavigationCommandReceipt(
            accepted=True,
            kind=NavigationCommandKind.TASK_CANCEL,
            task_id=task_id,
            request_id=request_id,
            reason="",
            endpoint_timestamp_s=100.0,
        )


def _make_planner(monkeypatch: pytest.MonkeyPatch, *, now: float = 100.0):
    clock = SimpleNamespace(now=now)
    monkeypatch.setattr("decision.modules.semantic_planner.time.time", lambda: clock.now)
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    planner = SemanticPlannerModule(llm_backend="mock", visual_search=True, streaming_visual_search=False)
    commands = _NavCommandsStub()
    service = GoalService(command_module="nav.commands")
    service.on_system_modules({"nav.commands": commands})
    service.setup()
    planner.setup()
    planner.on_system_modules({
        "nav.commands": commands,
        "nav.goals": service,
        "LLMModule": SimpleNamespace(client=SimpleNamespace(supports_vision=True)),
    })
    planner.nav_command.subscribe(service.goal_command._deliver)
    service.goal_status.subscribe(planner.goal_status._deliver)
    service.task_status.subscribe(planner.navigation_goal_status._deliver)
    statuses: list[str] = []
    planner.planner_status.subscribe(statuses.append)
    planner.navigation_state._deliver(NavigationState(boot_id="replay-nav", sequence=1, map_id="map-a"))
    pose = PoseStamped(Pose(Vector3(0.0, 0.0, 0.5), Quaternion.from_yaw(0.0)), frame_id="map", ts=clock.now)
    img = Image(data=np.zeros((32, 32, 3), dtype=np.uint8), format=ImageFormat.BGR, ts=clock.now)
    planner.observation._deliver(SemanticObservation(
        product_session_id=planner._product_session_id,
        sequence=1,
        source_ts=clock.now,
        source_generation=10,
        map_id="map-a",
        status="negative",
        image=img,
        robot_pose=pose,
        scene_graph=SceneGraph(frame_id="map", ts=clock.now, map_id="map-a", objects=[]),
    ))
    return planner, commands, statuses, clock


# Trace 1 (ep_02 / ep_04): spatial dedup <= 0.85m, cap 6, and terminal failure without hang.
def test_replay_ep02_ep04_candidate_cap(monkeypatch: pytest.MonkeyPatch):
    planner, _cmds, statuses, clock = _make_planner(monkeypatch)
    owner = "agent-replay-1"
    planner.submit_owned_instruction("find television", owner)

    planner._visual_grounded_targets["visual-target-1"] = ObjectTarget("visual-target-1", "houseplant", (7.44, -9.95, 0.63))
    assert planner._duplicate_visual_target_id((7.35, -9.56, 0.29)) == "visual-target-1"
    assert planner._duplicate_visual_target_id((8.50, -9.95, 0.63)) is None

    for idx in range(6):
        oid = f"visual-target-{idx + 1}"
        planner._visual_grounded_targets[oid] = ObjectTarget(oid, "television", (2.0 + idx * 1.5, 0.0, 1.0))
        planner._object_candidates[oid] = "mismatch"

    planner._visual_grounded_targets["visual-target-7"] = ObjectTarget("visual-target-7", "television", (12.0, 0.0, 1.0))
    planner._current_robot_pose = PoseStamped(Pose(Vector3(0.0, 0.0, 0.5), Quaternion.from_yaw(0.0)), frame_id="map", ts=clock.now)
    planner._queue_observation_goal("find television", "visual-target-7")

    assert "TARGET_SEARCH_EXHAUSTED" in statuses
    owned = planner.owned_instruction_status(owner)
    assert owned["terminal"] is True
    assert owned["success"] is False
    assert owned["state"] == "TARGET_SEARCH_EXHAUSTED"


# Trace 2 (ep_08): visual mismatch under stale scene resumes native search atomically.
def test_replay_ep08_mismatch_resume(monkeypatch: pytest.MonkeyPatch):
    planner, _cmds, statuses, clock = _make_planner(monkeypatch)
    owner = "agent-replay-2"
    planner._goal_resolver = SimpleNamespace(
        maybe_reload_kg=lambda: None,
        fast_resolve=lambda *a, **k: SimpleNamespace(confidence=0.1, candidate_id="", action="explore"),
    )
    planner.submit_owned_instruction("find sofa", owner)

    target = ObjectTarget("visual-target-1", "sofa", (4.0, 0.0, 0.6))
    planner._visual_grounded_targets[target.object_id] = target
    planner._object_candidates[target.object_id] = "approaching"
    goal_pose = PoseStamped(Pose(Vector3(2.8, 0.0, 0.5), Quaternion.from_yaw(0.0)), frame_id="map", ts=clock.now)
    task = GoalExecution(
        "goal-ep08",
        "req-ep08",
        planner._symbolic_llm_instruction_epoch,
        "find sofa",
        "object",
        goal_pose,
        state="reached",
        terminal=True,
        target=target,
    )
    planner._active_goal = task

    state = TargetVerification(
        task.task_id,
        planner._symbolic_llm_instruction_epoch,
        "find sofa",
        target,
        clock.now,
        999999.0,
    )
    planner._verification = task.verification = state
    planner._current_scene_graph = None
    planner._current_robot_pose = PoseStamped(Pose(Vector3(2.8, 0.0, 0.5), Quaternion.from_yaw(0.0)), frame_id="map", ts=clock.now - 5.0)
    planner._latest_observation = None

    planner._finish_target_verification(state, "mismatch", "single_seat_armchair")

    assert planner._verification is None
    assert target.position in planner._visual_rejected_positions
    assert "SEARCH_WAITING_FOR_OBSERVATION" in statuses
    owned = planner.owned_instruction_status(owner)
    assert owned["terminal"] is False
    assert owned["state"] != "TARGET_MISMATCH"


# Trace 3 (ep_10): unprojected depth point downgrades high-confidence hit with [unprojected_3d].
def test_replay_ep10_unprojected_downgrade(monkeypatch: pytest.MonkeyPatch):
    planner, _cmds, _statuses, clock = _make_planner(monkeypatch)
    planner._current_instruction = "find television"
    search = planner._search = SimpleNamespace(
        instruction="find television",
        instruction_epoch=planner._symbolic_llm_instruction_epoch,
        pending=True,
        retry_after=0.0,
        rejected=[],
        moves=0,
    )
    planner._search_is_current = lambda s: s is search

    h, w = 120, 160
    depth = np.full((h, w), 3.0, dtype=np.float32)
    depth[:20, -20:] = 0.0
    rgb = np.full((h, w, 3), 100, dtype=np.uint8)
    cam_mat = np.array(
        [[0.0, 0.0, 1.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.5], [0.0, 0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    obs = SemanticObservation(
        product_session_id=planner._product_session_id,
        sequence=2,
        source_ts=clock.now,
        source_generation=10,
        map_id="map-a",
        status="negative",
        image=Image(rgb, format=ImageFormat.BGR, ts=clock.now),
        depth=Image(depth, format=ImageFormat.DEPTH_F32, ts=clock.now),
        camera_info=CameraIntrinsics(fx=120.0, fy=120.0, cx=80.0, cy=60.0, width=w, height=h),
        map_from_camera=cam_mat,
    )
    robot = PoseStamped(Pose(Vector3(0.0, 0.0, 0.5), Quaternion.from_yaw(0.0)), frame_id="map", ts=clock.now)
    cands = [VisualSearchCandidate("B", 3.0, 0.0, 0.5, 0.0, 3.0, 20, 40.0, 0.0, "E")]
    queued: list[tuple[str, str]] = []
    monkeypatch.setattr(planner, "_queue_observation_goal", lambda inst, oid, **kw: queued.append((inst, oid)))
    monkeypatch.setattr(planner, "_select_and_dispatch_search_candidate", lambda *a, **kw: None)

    planner._visual_search_pending = {
        "request_id": "req-ep10",
        "step_idx": 4,
        "search": search,
        "obs": obs,
        "robot": robot,
        "som_bgr": rgb,
        "projected": cands,
        "raw_candidates": [{"x": 3.0, "y": 0.0, "z": 0.5, "yaw": 0.0}],
        "preview": lambda x, y, z: {"feasible": True, "path": [{"x": x, "y": y, "z": z}]},
        "had_history": False,
        "midroute": False,
    }
    resp = LLMResponse(
        request_id="req-ep10",
        model="mock-vlm",
        text=json.dumps({
            "scene": "hallway edge",
            "target_visible": True,
            "confidence": "high",
            "object_point": [995, 5],
            "candidate_id": "B",
            "candidate_scores": {"B": 7},
            "reason": "glowing screen edge",
        }),
    )
    planner._on_visual_search_response(resp)

    assert queued == []
    assert "[unprojected_3d]" in planner._last_visual_search_reason
    assert not any(k.startswith("visual-target") for k in planner._visual_grounded_targets)


# Trace 4 (ep_03): ExecutionCritic loop escalates to fallback RouteReview backtrack + reject branch.
def test_replay_ep03_critic_backtrack():
    mem = OnlineSceneMemory()
    mem.record_pose(0.0, 0.0, 0.5, 0.0, snapshot_id="snap_01")
    mem.record_pose(3.0, 0.0, 0.5, 0.0, snapshot_id="snap_02")
    mem.record_pose(6.0, 0.0, 0.5, 0.0, snapshot_id="snap_03")

    critic = ExecutionCritic(loop_revisit_m=1.4, loop_min_arc_m=3.5)
    alerts = []
    for x, y in [(6.0, 0.0), (8.2, 0.0), (8.2, 1.0), (6.1, 0.2)]:
        alerts.extend(critic.step((x, y, 0.5, 0.0), instruction="find houseplant", progress_count=1))

    assert any(a.kind == "loop_suspected" for a in alerts)
    table = mem.visited_node_table((6.1, 0.2, 0.5, 0.0), limit=12)
    verdict = fallback_route_review("loop_suspected", failure_count=1, visited_nodes=table, current_node_id=mem.current_node_id)
    assert verdict.decision == "backtrack"
    first_ret = verdict.return_node_id
    assert first_ret in {0, 1}

    assert mem.mark_branch_rejected(first_ret, "loop_suspected") is True
    updated_table = mem.visited_node_table((6.1, 0.2, 0.5, 0.0), limit=12)
    next_verdict = fallback_route_review("loop_suspected", failure_count=1, visited_nodes=updated_table, current_node_id=mem.current_node_id)
    assert next_verdict.decision == "backtrack"
    assert next_verdict.return_node_id != first_ret


# Trace 5 (m2): hits>=2 room gating, zero shipping container pollution, contrastive prompt & metric_hints.
def test_replay_m2_contrastive_and_gating():
    assert "shipping container" not in fast_vision_server._INDUSTRIAL_LANDMARK_CLASSES
    pos, negs, _ = fast_vision_server._build_clip_prompts("找到橙色仓库货架")
    assert any("rack" in p or "storage" in p for p in pos)
    assert any("tool cart" in n or "drawer" in n for n in negs)

    mem = OnlineSceneMemory()
    mem.observe_landmark("tool cart", (2.0, 1.0, 0.5), conf=0.9)
    room_prov, _ = mem.infer_zone_room(2.0, 1.0, radius_m=3.0)
    assert room_prov == "unknown"
    prov_clusters = mem.room_clusters(anchor_xy=(0.0, 0.0))
    assert prov_clusters and prov_clusters[0]["provisional"] is True and prov_clusters[0]["confirmed_count"] == 0

    mem.observe_landmark("dining table", (2.1, 1.1, 0.7), conf=0.9)
    mem.observe_landmark("dining table", (2.2, 1.1, 0.7), conf=0.9)
    room_conf, _ = mem.infer_zone_room(2.0, 1.0, radius_m=3.0)
    assert room_conf == "dining"

    target = ObjectTarget("rack-0", "storage rack", (57.79, 42.77, 0.49))
    sample = VerificationSample(
        timestamp=10.0,
        position=(57.79, 42.77, 0.49),
        robot_position=(56.0, 42.0, 0.5),
        bbox=(200, 140, 420, 340),
        bgr=np.full((480, 640, 3), 120, dtype=np.uint8),
    )
    state = TargetVerification("t-m2", 1, "find the orange warehouse storage rack", target, 10.0, 20.0)
    msgs = SemanticPlannerModule._augment_verification_messages(
        verification_messages(state.instruction, target, sample),
        state,
        sample,
    )
    sys_txt = str(msgs[0]["content"])
    assert "waist-high wheeled rolling drawer cart" in sys_txt
    assert "Metric hint: candidate center z=0.49m" in sys_txt
    meta = json.loads(msgs[1]["content"][0]["text"])
    assert meta["metric_hints"]["target_z_m"] == pytest.approx(0.49, abs=1e-6)
    assert meta["metric_hints"]["bbox_wh_frac"] == [round(220 / 640, 2), round(200 / 480, 2)]


# Trace 6 (ep_01 / m2 tool waste): map_revision injection, query_world_map dedup & modifiers.
def test_replay_tool_waste_and_modifiers():
    mem = OnlineSceneMemory()
    mem.record_pose(0.0, 0.0, 0.5, 0.0, snapshot_id="snap_01")
    mem.observe_landmark("chair", (2.0, 0.5, 0.4), conf=0.8)
    mem.observe_landmark("chair", (2.1, 0.5, 0.4), conf=0.85)
    ledger = ClauseLedger.from_instruction("go past doorway then find sofa", start_pose=(0.0, 0.0, 0.5))
    run = AgentRun(instruction="go past doorway then find sofa", clause_ledger=ledger)

    planner_stub = SimpleNamespace(world_memory=mem)
    agent_stub = SimpleNamespace(
        _backends={"SemanticPlannerModule": planner_stub},
        _robot_pos=(1.0, 0.2, 0.5),
        _current_robot_pose=(1.0, 0.2, 0.5, 0.0),
    )
    adapter = AgentWorldToolAdapter(agent_stub)
    state_blk = adapter.world_state_block(run)
    assert f"[WORLD_MEMORY rev={mem.revision}]" in state_blk["block"]
    assert "[VISITED_NODES]" in state_blk["block"]
    assert "[CLAUSE_LEDGER]" in state_blk["block"]

    tools = adapter.handlers(run, navigate_fn=lambda *a, **k: None)
    first = json.loads(tools["query_world_map"]())
    assert first.get("unchanged") is not True
    second = json.loads(tools["query_world_map"]())
    assert second["unchanged"] is True and second["map_revision"] == mem.revision

    mem.observe_landmark("sofa", (4.0, -1.0, 0.45), conf=0.9)
    third = json.loads(tools["query_world_map"]())
    assert third.get("unchanged") is not True and third["map_revision"] == mem.revision

    enriched = AgentPlannerModule._enrich_target_modifiers(
        "storage rack",
        "first navigate to the orange warehouse storage rack",
    )
    assert "orange warehouse storage rack" == enriched.lower()
