"""Tests for taboo/freshness frontier ranking and Agent ScoutNav + metacognition wiring."""

from __future__ import annotations

import asyncio
import json
import math
import time
from types import SimpleNamespace

import numpy as np
import pytest

from decision.modules.agent_planner import AgentPlannerModule
from decision.semantic_navigation.active_viewpoints import (
    MemorySiteHint,
    score_frontiers_with_memory,
)
from decision.semantic_navigation.agentic_harness import (
    LocalNavigationScout,
    camera_pose_from_robot,
)
from decision.semantic_navigation.evidence_store import LandmarkNode
from decision.semantic_navigation.metacognition import MetacognitiveMonitor
from decision.semantic_navigation.search_index import rank_memory_frontiers
from decision.tasks.agent import AgentLoop
from memory.spatial.episodic import SiteEvent
from memory.spatial.place_forest import SemanticPlaceForest
from memory.spatial.relations import TemporalRelationGraph
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationState


def _pinhole_k(w: int = 320, h: int = 240, fov_deg: float = 60.0) -> np.ndarray:
    f = (0.5 * w) / math.tan(math.radians(fov_deg * 0.5))
    return np.array(
        [[f, 0.0, 0.5 * (w - 1)], [0.0, f, 0.5 * (h - 1)], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )


def _corridor_depth(w: int = 320, h: int = 240) -> np.ndarray:
    depth = np.full((h, w), 4.2, dtype=np.float32)
    depth[:, :85] = 0.65
    depth[:, 235:] = 0.65
    return depth


# Taboo zones from MetacognitiveMonitor suppress matching frontiers on both Rust and Python paths.
def test_taboo_suppresses_frontier(monkeypatch: pytest.MonkeyPatch) -> None:
    meta = MetacognitiveMonitor(stall_window_s=4.0, min_progress_m=0.3)
    meta.step(robot_xy=(-1.0, 0.0), goal_xy=(1.0, 0.0), ts=10.0)
    diag = meta.step(robot_xy=(-1.0, 0.0), goal_xy=(1.0, 0.0), ts=16.0)
    assert diag.should_intervene is True

    frontiers = [
        {"id": "f_taboo", "x": 1.0, "y": 0.0, "score": 0.78},
        {"id": "f_safe", "x": 8.0, "y": 0.0, "score": 0.58},
    ]
    penalties = [meta.penalty_at(f["x"], f["y"], now_ts=17.0) for f in frontiers]
    assert penalties[0] < -0.25 and penalties[1] == 0.0

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_ranked = score_frontiers_with_memory(frontiers, [], "cup", taboo_penalties=penalties)
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_ranked = score_frontiers_with_memory(frontiers, [], "cup", taboo_penalties=penalties)

    assert rs_ranked == py_ranked
    assert [r["id"] for r in rs_ranked] == ["f_safe", "f_taboo"]
    assert rs_ranked[1]["memory_delta"] < -0.25
    assert "taboo_zone" in rs_ranked[1]["memory_reason"]


# Stale PlaceForest zones receive monotonic revisit priority while taboo zones remain suppressed.
def test_freshness_boosts_stale_zone() -> None:
    forest = SemanticPlaceForest()
    z_fresh = forest.upsert_zone("office", (1.0, 0.0), ("desk",), ts=7200.0)
    z_mid = forest.upsert_zone("kitchen", (5.0, 0.0), ("sink",), ts=3600.0)
    z_stale = forest.upsert_zone("library", (9.0, 0.0), ("table",), ts=0.0)
    z_taboo = forest.upsert_zone("corridor", (13.0, 0.0), ("chair",), ts=0.0)

    now_ts = 7200.0
    frontiers = [
        {"id": "fresh", "x": 1.0, "y": 0.0, "score": 0.62},
        {"id": "mid", "x": 5.0, "y": 0.0, "score": 0.55},
        {"id": "stale", "x": 9.0, "y": 0.0, "score": 0.55},
        {"id": "stale_taboo", "x": 13.0, "y": 0.0, "score": 0.60},
    ]
    zone_ids = (z_fresh.place_id, z_mid.place_id, z_stale.place_id, z_taboo.place_id)
    bonuses = [1.0 - forest.freshness_at(pid, now_ts, half_life_s=3600.0) for pid in zone_ids]
    penalties = [0.0, 0.0, 0.0, -0.42]

    ranked = score_frontiers_with_memory(
        frontiers,
        [],
        "cup",
        taboo_penalties=penalties,
        freshness_bonuses=bonuses,
    )
    assert [r["id"] for r in ranked] == ["stale", "mid", "fresh", "stale_taboo"]
    assert "stale_zone_revisit" in ranked[0]["memory_reason"]
    assert ranked[0]["memory_delta"] > ranked[1]["memory_delta"] > 0.0
    assert ranked[-1]["memory_delta"] < 0.0
    assert "taboo_zone" in ranked[-1]["memory_reason"]


# rank_memory_frontiers forwards taboo/freshness modifiers and preserves omitted-arg parity.
def test_rank_frontiers_modifiers(monkeypatch: pytest.MonkeyPatch) -> None:
    grouped = {
        "cup_1": [
            SiteEvent("snap_01", 10.0, 1, "cup_1", "cup", "red", (1.0, 0.0, 0.8), "seen", 10.0, 1, None, None),
        ]
    }
    graph = TemporalRelationGraph()
    nodes = [LandmarkNode("desk", 1.0, 0.0, 0.7, 0.9, hits=2, site="desk_1")]
    frontiers = [
        {"id": "near_taboo", "x": 2.0, "y": 0.0, "score": 0.72},
        {"id": "stale_spot", "x": 10.0, "y": 0.0, "score": 0.58},
    ]

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_base = rank_memory_frontiers(frontiers, "cup", grouped, grouped, graph, nodes)
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_base = rank_memory_frontiers(frontiers, "cup", grouped, grouped, graph, nodes)
    assert rs_base == py_base

    ranked = rank_memory_frontiers(
        frontiers,
        "cup",
        grouped,
        grouped,
        graph,
        nodes,
        taboo_penalties=[-0.45, 0.0],
        freshness_bonuses=[0.0, 0.9],
    )
    assert [r["id"] for r in ranked] == ["stale_spot", "near_taboo"]
    assert "stale_zone_revisit" in ranked[0]["memory_reason"]
    assert "taboo_zone" in ranked[1]["memory_reason"]


# Unmodified calls preserve exact base scoring and Rust/Python parity.
def test_frontier_parity_omitted_args(monkeypatch: pytest.MonkeyPatch) -> None:
    frontiers = [
        {"id": "a", "x": 0.2, "y": 0.0, "score": 0.70},
        {"id": "b", "x": 3.0, "y": 0.0, "score": 0.60},
    ]
    hints = [MemorySiteHint("s1", "cup", (0.0, 0.0, 0.8), "clear", 5.0)]
    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_out = score_frontiers_with_memory(frontiers, hints, "cup")
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_out = score_frontiers_with_memory(frontiers, hints, "cup")
    assert rs_out == py_out
    assert "taboo_zone" not in str(rs_out)
    assert "stale_zone_revisit" not in str(rs_out)


# AgentLoop skips LLM calls on cruise RGB-D frames and wakes on tight clearance or alerts.
def test_agent_loop_scout_gating() -> None:
    k = _pinhole_k()
    corridor = _corridor_depth()
    tight = np.full((240, 320), 0.78, dtype=np.float32)

    frames = []
    for i in range(6):
        rx = float(i) * 0.65
        frames.append(
            {
                "robot_x": rx,
                "robot_y": 0.0,
                "robot_z": 0.0,
                "robot_yaw": 0.0,
                "visible_objects": "none",
                "nav_status": "EXECUTING",
                "memory_context": "none",
                "camera_available": False,
                "depth_image": corridor,
                "camera_intrinsics": k,
                "cam_to_world": camera_pose_from_robot((rx, 0.0, 0.0, 0.0)),
                "ts": 10.0 + i * 0.5,
            }
        )
    # Frame 6 (ts=13.0, elapsed >= 2.0s) presents tight obstacle clearance -> triggers Scout think.
    frames.append(
        {
            "robot_x": 3.9,
            "robot_y": 0.0,
            "robot_z": 0.0,
            "robot_yaw": 0.0,
            "visible_objects": "chair",
            "nav_status": "EXECUTING",
            "memory_context": "none",
            "camera_available": False,
            "depth_image": tight,
            "camera_intrinsics": k,
            "cam_to_world": camera_pose_from_robot((3.9, 0.0, 0.0, 0.0)),
            "ts": 13.0,
        }
    )

    frame_iter = iter(frames)
    llm_calls: list[list[dict]] = []

    class _ScoutLLM:
        async def chat_with_tools(self, messages, tools=None):
            del tools
            llm_calls.append(list(messages))
            if len(llm_calls) == 1:
                return {"content": "Continuing corridor cruise."}
            return {
                "tool_calls": [
                    {"id": "done-1", "type": "function", "function": {"name": "done", "arguments": '{"summary":"stopped for obstacle","success":true}'}}
                ]
            }

    scout = LocalNavigationScout(min_think_interval_s=1.5, max_think_interval_s=20.0, caution_clearance_m=1.0)
    loop = AgentLoop(
        llm_client=_ScoutLLM(),
        tool_registry={},
        tool_list=[],
        context_fn=lambda: next(frame_iter, frames[-1]),
        max_steps=4,
        timeout=10.0,
        scout=scout,
        scout_poll_s=0.0,
    )
    state = asyncio.run(loop.run("patrol corridor"))
    assert state.completed is True
    assert not state.failure_reason
    assert len(llm_calls) == 2
    assert state.scout_skipped == 5
    assert state.scout_triggers == ["initial_orientation", "tight_clearance"]
    assert any("[SCOUT reason=tight_clearance" in str(m.get("content", "")) for m in llm_calls[1])

    # Without attached camera/depth frames, scout never blocks normal LLM execution.
    no_frame_calls = 0

    class _PlainLLM:
        async def chat_with_tools(self, messages, tools=None):
            nonlocal no_frame_calls
            del messages, tools
            no_frame_calls += 1
            return {"tool_calls": [{"id": "d", "type": "function", "function": {"name": "done", "arguments": '{"summary":"ok","success":true}'}}]}

    plain_loop = AgentLoop(
        llm_client=_PlainLLM(),
        tool_registry={},
        tool_list=[],
        context_fn=lambda: {
            "robot_x": 0.0,
            "robot_y": 0.0,
            "visible_objects": "none",
            "nav_status": "IDLE",
            "memory_context": "none",
            "camera_available": False,
        },
        scout=LocalNavigationScout(),
        scout_poll_s=0.0,
    )
    plain_state = asyncio.run(plain_loop.run("check status"))
    assert plain_state.completed and no_frame_calls == 1 and plain_state.scout_skipped == 0


# AgentPlannerModule wires ScoutNav gating and exposes live metacognition state.
def test_agent_planner_scout_and_meta(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    scout = LocalNavigationScout(min_think_interval_s=1.5, max_think_interval_s=20.0, caution_clearance_m=1.0)
    agent = AgentPlannerModule(llm_backend="mock", scout_enabled=True, scout=scout)
    agent.setup()
    try:
        assert isinstance(agent._metacognition, MetacognitiveMonitor)
        assert agent._guide.metacognition is agent._metacognition
        assert agent._guide.scout is agent._scout

        k = _pinhole_k()
        corridor = _corridor_depth()
        open_junction = np.full((240, 320), 4.2, dtype=np.float32)

        agent._current_robot_pose = PoseStamped(
            Pose(Vector3(0.0, 0.0, 0.0), Quaternion.from_yaw(0.0)),
            frame_id="map",
            ts=10.0,
        )
        agent._pose_rx_mono = 1e9
        agent._robot_pos = np.array([0.0, 0.0, 0.0])

        p0 = agent.step_scout(depth=corridor, K=k, cam_to_world=camera_pose_from_robot((0.0, 0.0, 0.0, 0.0)), ts=10.0)
        assert p0 is not None and p0.should_think is True and p0.reason == "initial_orientation"

        agent._robot_pos = np.array([0.65, 0.0, 0.0])
        p1 = agent.step_scout(depth=corridor, K=k, cam_to_world=camera_pose_from_robot((0.65, 0.0, 0.0, 0.0)), ts=10.5)
        assert p1 is not None and p1.should_think is False and p1.reason == "cruise_follow_plan"

        # Open junction after min interval triggers junction_branch.
        agent._robot_pos = np.array([1.4, 0.0, 0.0])
        p2 = agent.step_scout(depth=open_junction, K=k, cam_to_world=camera_pose_from_robot((1.4, 0.0, 0.0, 0.0)), ts=13.5)
        assert p2 is not None and p2.should_think is True and p2.reason == "junction_branch"

        # End-to-end AgentLoop inside AgentPlannerModule skips cruise frames cleanly.
        tick = {"n": 0}
        llm_prompts: list[list[dict]] = []

        class _PlannerLLM:
            supports_vision = False

            async def chat_with_tools(self, messages, tools=None):
                del tools
                llm_prompts.append(list(messages))
                if len(llm_prompts) == 1:
                    return {"content": "Cruising forward."}
                return {
                    "tool_calls": [
                        {"id": "d1", "type": "function", "function": {"name": "done", "arguments": '{"summary":"junction reached","success":true}'}}
                    ]
                }

        orig_ctx = agent._agent_context

        def _advancing_ctx(*, search_hint: str = "") -> dict:
            idx = tick["n"]
            tick["n"] += 1
            rx = idx * 0.65
            ts = 20.0 + idx * 0.5
            is_junc = idx >= 6
            agent._robot_pos = np.array([rx, 0.0, 0.0])
            agent.update_rgbd_observation(
                depth=open_junction if is_junc else corridor,
                K=k,
                cam_to_world=camera_pose_from_robot((rx, 0.0, 0.0, 0.0)),
                ts=ts,
            )
            return orig_ctx(search_hint=search_hint)

        monkeypatch.setattr(agent, "_agent_context", _advancing_ctx)
        agent._llm_client = _PlannerLLM()
        agent._scout = LocalNavigationScout(min_think_interval_s=0.8, max_think_interval_s=20.0, caution_clearance_m=1.0)
        run = agent._new_run("report status")
        run.requires_execution_evidence = False
        state = asyncio.run(agent._run_agent_loop("report status", run=run))
        assert state.completed is True
        assert len(llm_prompts) == 2
        assert state.scout_skipped >= 2
        assert state.scout_triggers[0] == "initial_orientation"
        assert state.scout_triggers[-1] == "junction_branch"
    finally:
        agent.stop()


# AgentWorldToolAdapter.world_state_block() exposes live taboo zones from AgentPlannerModule._metacognition.
def test_agent_meta_world_block(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock")
    agent.setup()
    try:
        agent.navigation_state._deliver(NavigationState(boot_id="b1", map_id="office", map_content_epoch=1, sequence=1))
        agent._metacognition.step(robot_xy=(1.0, 1.0), goal_xy=(3.0, 2.0), ts=10.0)
        diag = agent._metacognition.step(robot_xy=(1.0, 1.0), goal_xy=(3.0, 2.0), ts=20.0)
        assert diag.should_intervene is True

        run = agent._new_run("find cup")
        block = agent._world_tools.world_state_block(run)
        assert "[TABOO_ZONES]" in block["block"]
        assert "(3.0,2.0)" in block["block"]

        ctx = agent._agent_context()
        assert "[TABOO_ZONES]" in ctx["world_state_block"]
        assert "(3.0,2.0)" in ctx["taboo_summary"]
        health_info = agent.health()["agent_planner"]
        assert health_info["metacognition"]["active_taboo_count"] == 1
        assert json.loads(agent.get_agent_status())["run_id"] == run.run_id

        # Switching map context clears metacognitive taboo zones and cached depth.
        agent._observation_depth = np.ones((8, 8), dtype=np.float32)
        agent.navigation_state._deliver(NavigationState(boot_id="b1", map_id="warehouse", map_content_epoch=1, sequence=2))
        assert agent._observation_depth is None
        assert agent._metacognition.active_taboo_zones() == []

        # Live taboo addition during stationary AgentLoop execution refreshes system state block.
        prompts_seen: list[list[dict]] = []

        class _TabooLLM:
            async def chat_with_tools(self, messages, tools=None):
                del tools
                prompts_seen.append(list(messages))
                if len(prompts_seen) == 1:
                    return {"tool_calls": [{"id": "s1", "type": "function", "function": {"name": "say", "arguments": '{"text":"checking"}'}}]}
                return {"tool_calls": [{"id": "d2", "type": "function", "function": {"name": "done", "arguments": '{"summary":"done","success":true}'}}]}

        def _say_and_stall(text: str) -> str:
            agent._metacognition.step(robot_xy=(0.0, 0.0), goal_xy=(2.0, 0.0), ts=50.0)
            agent._metacognition.step(robot_xy=(0.0, 0.0), goal_xy=(2.0, 0.0), ts=62.0)
            return f"Said: {text}"

        agent._llm_client = _TabooLLM()
        run2 = agent._new_run("report status")
        run2.requires_execution_evidence = False
        loop2 = AgentLoop(
            llm_client=agent._llm_client,
            tool_registry={},
            tool_list=[],
            tool_handlers={"say": _say_and_stall},
            context_fn=agent._agent_context,
            max_steps=4,
            timeout=10.0,
        )
        st2 = asyncio.run(loop2.run("report status"))
        assert st2.completed is True
        assert any("[TABOO_ZONES]" in str(m.get("content", "")) for m in prompts_seen[1])
    finally:
        agent.stop()


# ScoutNav triggers thinking cleanly on both critic_alert and progress_stall.
def test_scout_alert_and_stall() -> None:
    k = _pinhole_k()
    corridor = _corridor_depth()
    frames = [
        {
            "robot_x": 0.0, "robot_y": 0.0, "robot_z": 0.0, "robot_yaw": 0.0,
            "visible_objects": "none", "nav_status": "EXECUTING", "memory_context": "none",
            "camera_available": False, "depth_image": corridor, "camera_intrinsics": k,
            "cam_to_world": camera_pose_from_robot((0.0, 0.0, 0.0, 0.0)), "ts": 1.0,
        },
        {
            "robot_x": 0.5, "robot_y": 0.0, "robot_z": 0.0, "robot_yaw": 0.0,
            "visible_objects": "none", "nav_status": "EXECUTING", "memory_context": "none",
            "camera_available": False, "depth_image": corridor, "camera_intrinsics": k,
            "cam_to_world": camera_pose_from_robot((0.5, 0.0, 0.0, 0.0)), "ts": 1.5,
        },
        {
            "robot_x": 1.0, "robot_y": 0.0, "robot_z": 0.0, "robot_yaw": 0.0,
            "visible_objects": "none", "nav_status": "EXECUTING", "memory_context": "none",
            "camera_available": False, "depth_image": corridor, "camera_intrinsics": k,
            "cam_to_world": camera_pose_from_robot((1.0, 0.0, 0.0, 0.0)), "ts": 2.0,
            "critic_alerts": [{"kind": "doorway_block"}],
        },
        {
            "robot_x": 1.0, "robot_y": 0.0, "robot_z": 0.0, "robot_yaw": 0.0,
            "visible_objects": "none", "nav_status": "EXECUTING", "memory_context": "none",
            "camera_available": False, "depth_image": corridor, "camera_intrinsics": k,
            "cam_to_world": camera_pose_from_robot((1.0, 0.0, 0.0, 0.0)), "ts": 2.5,
        },
        {
            "robot_x": 1.0, "robot_y": 0.0, "robot_z": 0.0, "robot_yaw": 0.0,
            "visible_objects": "none", "nav_status": "EXECUTING", "memory_context": "none",
            "camera_available": False, "depth_image": corridor, "camera_intrinsics": k,
            "cam_to_world": camera_pose_from_robot((1.0, 0.0, 0.0, 0.0)), "ts": 4.2,
        },
    ]
    it = iter(frames)
    calls = 0

    class _AlertLLM:
        async def chat_with_tools(self, messages, tools=None):
            nonlocal calls
            del messages, tools
            calls += 1
            if calls < 3:
                return {"content": "ack"}
            return {"tool_calls": [{"id": "d", "type": "function", "function": {"name": "done", "arguments": '{"summary":"stalled","success":true}'}}]}

    loop = AgentLoop(
        llm_client=_AlertLLM(),
        tool_registry={},
        tool_list=[],
        context_fn=lambda: next(it, frames[-1]),
        max_steps=5,
        timeout=10.0,
        scout=LocalNavigationScout(min_think_interval_s=1.0, max_think_interval_s=30.0, stall_steps=2),
        scout_poll_s=0.0,
    )
    st = asyncio.run(loop.run("navigate"))
    assert st.completed is True
    assert st.scout_skipped == 2
    assert st.scout_triggers == ["initial_orientation", "critic_alert", "progress_stall"]
