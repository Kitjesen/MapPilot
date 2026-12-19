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


# Taboo penalties and hard site suppressions strictly dominate staleness/anchor/prior bonuses on both Rust and Python.
def test_taboo_dominates_prior(monkeypatch: pytest.MonkeyPatch) -> None:
    frontiers = [
        {"id": "f_taboo_stale", "x": 1.0, "y": 0.0, "score": 0.65},
        {"id": "f_refuted_stale", "x": 4.0, "y": 0.0, "score": 0.65},
        {"id": "f_clean", "x": 8.0, "y": 0.0, "score": 0.60},
    ]
    hints = [
        MemorySiteHint("site_cup_refuted", "cup", (4.0, 0.0, 0.8), "clear", 5.0),
    ]
    anchors = ((1.0, 0.0), (4.0, 0.0))
    room_priors = (0.30, 0.30, 0.0)
    taboo = (-0.30, 0.0, 0.0)
    fresh = (1.0, 1.0, 0.0)

    monkeypatch.delenv("LINGTU_VISION_CORE_DISABLE", raising=False)
    rs_ranked = score_frontiers_with_memory(
        frontiers,
        hints,
        "cup",
        anchor_positions=anchors,
        room_priors=room_priors,
        taboo_penalties=taboo,
        freshness_bonuses=fresh,
    )
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    py_ranked = score_frontiers_with_memory(
        frontiers,
        hints,
        "cup",
        anchor_positions=anchors,
        room_priors=room_priors,
        taboo_penalties=taboo,
        freshness_bonuses=fresh,
    )

    assert rs_ranked == py_ranked
    assert rs_ranked[0]["id"] == "f_clean"
    by_id = {row["id"]: row for row in rs_ranked}
    assert by_id["f_taboo_stale"]["memory_delta"] <= -0.30
    assert "stale_zone_revisit" not in by_id["f_taboo_stale"].get("memory_reason", "")
    assert by_id["f_refuted_stale"]["memory_delta"] <= -0.10
    assert "stale_zone_revisit" not in by_id["f_refuted_stale"].get("memory_reason", "")


# MetacognitiveMonitor records failures explicitly, refreshes repeat TTL, and clears transient blocks on open traversal.
def test_meta_record_and_prune(monkeypatch: pytest.MonkeyPatch) -> None:
    meta = MetacognitiveMonitor(taboo_radius_m=1.5, taboo_ttl_s=10.0, stall_window_s=3.0, min_progress_m=0.3)
    r1 = meta.record_failure((3.0, 4.0), ts=100.0, reason="nav_rejected")
    assert r1 is not None and math.isclose(r1.expires_ts, 110.0)

    # Repeat failure near same spot extends TTL rather than silently keeping old expiry.
    r2 = meta.record_failure((3.2, 4.1), ts=106.0, reason="nav_rejected")
    assert r2 is not None and math.isclose(r2.expires_ts, 116.0)
    assert len(meta.active_taboo_zones(now_ts=112.0)) == 1

    # reset_trip preserves spatial taboo rules while reset() clears them.
    meta.reset_trip()
    assert len(meta.active_taboo_zones(now_ts=112.0)) == 1

    # Traversing cleanly with open clearance (>=1.8 m) lifts transient blocked_approach rules.
    meta.step(robot_xy=(1.5, 4.0), goal_xy=(5.0, 4.0), ts=106.5, clearance_m=2.5)
    meta.step(robot_xy=(3.1, 4.0), goal_xy=(5.0, 4.0), ts=107.5, clearance_m=2.5)
    assert meta.active_taboo_zones(now_ts=107.5) == []

    # Idle _prune(None) uses monotonic elapsed time against last observed timestamp.
    clock = {"mono": 50.0}
    monkeypatch.setattr("decision.semantic_navigation.metacognition.time.monotonic", lambda: clock["mono"])
    meta.record_failure((1.0, 1.0), ts=200.0)
    assert len(meta.active_taboo_zones(now_ts=None)) == 1
    clock["mono"] = 62.0
    assert meta.active_taboo_zones(now_ts=None) == []


# Scout reports acute <0.45m frontal clearance, urgent deltas wake cruise ticks, and repeated nav failures steer recovery.
def test_scout_block_urgent_wake() -> None:
    k = _pinhole_k()
    corridor = _corridor_depth()
    wall_depth = np.full((240, 320), 0.35, dtype=np.float32)

    scout = LocalNavigationScout(min_think_interval_s=0.5, max_think_interval_s=20.0, caution_clearance_m=1.0)
    p0 = scout.observe(None, corridor, k, camera_pose_from_robot((0.0, 0.0, 0.0, 0.0)), robot_xy=(0.0, 0.0), ts=1.0)
    assert p0.should_think is True
    p_wall = scout.observe(None, wall_depth, k, camera_pose_from_robot((0.5, 0.0, 0.0, 0.0)), robot_xy=(0.5, 0.0), ts=2.0)
    assert p_wall.markers == []
    assert p_wall.min_clearance_m is not None and p_wall.min_clearance_m <= 0.45
    assert p_wall.should_think is True and p_wall.reason == "tight_clearance"

    # Urgent delta during cruise skip wakes AgentLoop immediately without triggering on pure pose motion.
    frames = [
        {"robot_x": 0.0, "robot_y": 0.0, "visible_objects": "none", "nav_status": "EXECUTING", "depth_image": corridor, "camera_intrinsics": k, "cam_to_world": camera_pose_from_robot((0.0, 0.0, 0.0, 0.0)), "ts": 1.0},
        {"robot_x": 0.65, "robot_y": 0.0, "visible_objects": "none", "nav_status": "EXECUTING", "depth_image": corridor, "camera_intrinsics": k, "cam_to_world": camera_pose_from_robot((0.65, 0.0, 0.0, 0.0)), "ts": 1.5},
        {"robot_x": 1.30, "robot_y": 0.0, "visible_objects": "cup", "nav_status": "FAILED", "depth_image": corridor, "camera_intrinsics": k, "cam_to_world": camera_pose_from_robot((1.30, 0.0, 0.0, 0.0)), "ts": 2.0},
    ]
    it = iter(frames)
    recorded_failures: list[tuple[tuple[float, float], str]] = []
    prompts_seen: list[list[dict]] = []

    class _RecoveryLLM:
        async def chat_with_tools(self, messages, tools=None):
            del tools
            prompts_seen.append(list(messages))
            idx = len(prompts_seen)
            if idx == 1:
                return {"content": "Cruising corridor."}
            if idx <= 3:
                return {"tool_calls": [{"id": f"n{idx}", "type": "function", "function": {"name": "navigate_to", "arguments": '{"x":2.0,"y":1.0}'}}]}
            return {"tool_calls": [{"id": "d", "type": "function", "function": {"name": "done", "arguments": '{"summary":"recovered","success":true}'}}]}

    loop = AgentLoop(
        llm_client=_RecoveryLLM(),
        tool_registry={"navigate_to": lambda x, y: {"accepted": False, "status": "FAILED", "x": x, "y": y}},
        tool_list=[],
        context_fn=lambda: next(it, frames[-1]),
        max_steps=6,
        timeout=10.0,
        scout=LocalNavigationScout(min_think_interval_s=1.5, max_think_interval_s=20.0),
        scout_poll_s=0.0,
        on_nav_failure=lambda xy, reason: recorded_failures.append((xy, reason)),
    )
    st = asyncio.run(loop.run("find cup"))
    assert st.completed is True
    assert st.scout_skipped == 1
    assert "urgent_world_delta" in st.scout_triggers
    assert len(recorded_failures) == 2
    assert any("[NAV_FAILED_REPEAT]" in str(m.get("content", "")) for m in prompts_seen[-1])
    assert any("[SCOUT reason=urgent_world_delta" in str(m.get("content", "")) for m in prompts_seen[1])

    # Simultaneous Scout wake + urgent delta syncs Updated state, and CANCELLED/UNAVAILABLE are excluded from nav failures.
    tight = np.full((240, 320), 0.78, dtype=np.float32)
    sim_frames = [
        {"robot_x": 0.0, "robot_y": 0.0, "visible_objects": "none", "nav_status": "EXECUTING", "depth_image": corridor, "camera_intrinsics": k, "cam_to_world": camera_pose_from_robot((0.0, 0.0, 0.0, 0.0)), "ts": 10.0},
        {"robot_x": 0.0, "robot_y": 0.0, "visible_objects": "table", "nav_status": "FAILED", "depth_image": tight, "camera_intrinsics": k, "cam_to_world": camera_pose_from_robot((0.0, 0.0, 0.0, 0.0)), "ts": 13.0},
    ]
    sim_it = iter(sim_frames)
    sim_prompts: list[list[dict]] = []
    sim_failures: list[tuple[tuple[float, float], str]] = []
    nav_outs = iter([
        {"terminal": True, "success": False, "state": "CANCELLED"},
        {"terminal": True, "success": False, "state": "NAVIGATION_UNAVAILABLE", "owned": False},
        {"terminal": True, "success": False, "state": "GOAL_REJECTED"},
        {"terminal": True, "success": False, "state": "TARGET_UNCONFIRMED"},
        {"terminal": True, "success": False, "state": "FAILED"},
    ])

    class _SimWakeLLM:
        async def chat_with_tools(self, messages, tools=None):
            del tools
            sim_prompts.append(list(messages))
            idx = len(sim_prompts)
            if idx == 1:
                return {"content": "Hold."}
            if idx <= 6:
                return {"tool_calls": [{"id": f"c{idx}", "type": "function", "function": {"name": "navigate_to", "arguments": '{"x":3.0,"y":1.0}'}}]}
            if idx == 7:
                return {"tool_calls": [{"id": "p_pre", "type": "function", "function": {"name": "point_to_navigate", "arguments": '{"u":100,"v":100}'}}]}
            return {"tool_calls": [{"id": "df", "type": "function", "function": {"name": "done", "arguments": '{"summary":"done","success":true}'}}]}

    loop2 = AgentLoop(
        llm_client=_SimWakeLLM(),
        tool_registry={
            "navigate_to": lambda x, y: next(nav_outs),
            "point_to_navigate": lambda u, v: {"ok": False, "error": "depth_unavailable"},
        },
        tool_list=[],
        context_fn=lambda: next(sim_it, sim_frames[-1]),
        max_steps=10,
        timeout=10.0,
        scout=LocalNavigationScout(min_think_interval_s=0.5, max_think_interval_s=20.0, caution_clearance_m=1.0),
        scout_poll_s=0.0,
        on_nav_failure=lambda xy, reason: sim_failures.append((xy, reason)),
    )
    st2 = asyncio.run(loop2.run("check recovery"))
    assert st2.completed is True
    assert any("Updated state:" in str(m.get("content", "")) and "visible=table" in str(m.get("content", "")) for m in sim_prompts[1])
    assert len(sim_failures) == 1
    assert st2.failed_spots == {(6, 2): 1}

    # Non-finite coordinates ("NaN"/"Inf") never raise in _track_nav_failure.
    loop2._track_nav_failure(st2, "navigate_to", {"x": "NaN", "y": float("inf")}, json.dumps({"accepted": False, "status": "FAILED"}), {})
    assert st2.failed_spots == {(6, 2): 1}


# Metacognition preserves rule expiry across reset_trip/rollback and filters non-spatial failures cleanly.
def test_meta_rollback_and_filter(monkeypatch: pytest.MonkeyPatch) -> None:
    import time as _t

    from decision.semantic_navigation.metacognition import is_spatial_failure

    for non_spatial in (
        "static_map_missing",
        "pose_missing",
        "navigation_unavailable",
        "pose_unavailable",
        "nav_unowned",
        "invalid_goal",
        "rejected",
        "target_unconfirmed",
        "CANCELLED",
        "superseded_task_id:wp-1",
        "execution_grid_stale",
        "binding_mismatch",
        "estop_active",
        "geofence_corrupt",
        "segment_exceeds_max_waypoints",
        "cloud_stale",
        "cloud_missing",
        "tf_missing",
        "tf_stale",
        "waiting_for_odometry",
        "localization_health_missing",
        "localization_health_stale",
        "localization_not_tracking",
        "localization_unhealthy",
        "control_mode_not_autonomy",
        "waypoint_mission_not_active",
        "empty_waypoint_chunk",
    ):
        assert is_spatial_failure(non_spatial) is False
    for spatial in ("", "nav_failed", "blocked", "all_stops_blocked", "route_blocked"):
        assert is_spatial_failure(spatial) is True

    m = MetacognitiveMonitor(taboo_ttl_s=30.0)
    m.record_failure((1.0, 2.0), ts=500.0, reason="blocked")
    m.reset_trip()
    assert len(m.active_taboo_zones(now_ts=10.0)) == 1
    assert m.active_taboo_zones(now_ts=45.0) == []

    # Monotonic TTL expiry also clears rules on active_taboo_zones(now_ts=None) after reset_trip().
    mono_clock = {"t": 1000.0}
    monkeypatch.setattr(_t, "monotonic", lambda: mono_clock["t"])
    m.record_failure((3.0, 4.0), ts=50.0, reason="blocked")
    m.reset_trip()
    mono_clock["t"] = 1035.0
    assert m.active_taboo_zones(now_ts=None) == []


# Unanchored/unavailable pose renders unavailable instead of (0.0, 0.0), and guide_to omits skip default.
def test_agent_pose_unavailable() -> None:
    from decision.tasks.agent import AGENT_TOOLS

    guide_schema = next(t["function"]["parameters"] for t in AGENT_TOOLS if t["function"]["name"] == "guide_to")
    fp_schema = guide_schema["properties"]["failure_policy"]
    assert "default" not in fp_schema and "stop" in fp_schema["description"]

    prompts: list[list[dict]] = []
    frame_list = [
        {"robot_x": 0.0, "robot_y": 0.0, "pose_available": False, "visible_objects": "none", "nav_status": "IDLE", "camera_available": False},
        {"robot_x": 2.0, "robot_y": 1.0, "pose_available": True, "visible_objects": "none", "nav_status": "IDLE", "camera_available": False},
        {"robot_x": 0.0, "robot_y": 0.0, "pose_available": False, "visible_objects": "none", "nav_status": "IDLE", "camera_available": False},
    ]
    frames = iter(frame_list)

    class _PoseLLM:
        async def chat_with_tools(self, messages, tools=None):
            del tools
            prompts.append(list(messages))
            if len(prompts) < 3:
                return {"tool_calls": [{"id": f"s{len(prompts)}", "type": "function", "function": {"name": "noop", "arguments": "{}"}}]}
            return {"tool_calls": [{"id": "d", "type": "function", "function": {"name": "done", "arguments": '{"summary":"ok","success":true}'}}]}

    loop = AgentLoop(
        llm_client=_PoseLLM(),
        tool_registry={"noop": lambda: "ok"},
        tool_list=[],
        context_fn=lambda: next(frames, frame_list[-1]),
        max_steps=4,
        timeout=5.0,
        scout=LocalNavigationScout(min_think_interval_s=0.0),
        scout_poll_s=0.0,
    )
    st = asyncio.run(loop.run("check pose"))
    assert st.completed is True
    assert "Current position: unavailable" in prompts[0][0]["content"]
    assert any("Updated state: position=(2.0,1.0)" in str(m.get("content", "")) for m in prompts[1])
    assert any("Updated state: position=unavailable" in str(m.get("content", "")) for m in prompts[2])


# Empty snapshots keep sim-clock metacognition taboo zones alive when score_frontiers receives now_ts=None.
def test_scorer_empty_snap_sim_taboo() -> None:
    from decision.frontiers.scorer import FREE_CELL, UNKNOWN_CELL, FrontierScorer
    from decision.semantic_navigation.scene_memory import OnlineSceneMemory

    grid = np.full((30, 30), UNKNOWN_CELL, dtype=np.int8)
    grid[:15, :] = FREE_CELL
    scorer = FrontierScorer(min_frontier_size=3, tsp_reorder=False)
    scorer.update_costmap(grid, resolution=0.2, origin_x=0.0, origin_y=0.0)
    extracted = scorer.extract_frontiers(np.array([1.0, 1.0]))
    assert extracted

    mem = OnlineSceneMemory()
    fx, fy = float(extracted[0].center_world[0]), float(extracted[0].center_world[1])
    mem.metacognition.record_failure((fx, fy), ts=50.0, reason="nav_failed")
    scored = scorer.score_frontiers("chair", np.array([1.0, 1.0]), scene_memory=mem, now_ts=None)
    assert scored and "taboo_zone" in scored[0].memory_reason
    assert len(mem.metacognition.active_taboo_zones(now_ts=50.0)) == 1


# SoM navigable marker extraction ranks fresh branches above taboo/visited/dead ones and draws distinct colors + boxes.
def test_som_rank_distort_and_taboo() -> None:
    from decision.semantic_navigation.agentic_harness import annotate_scout_frame, extract_navigable_points

    h, w = 240, 320
    k = np.array([[260.0, 0.0, 159.5], [0.0, 260.0, 119.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    cam_t = np.array(
        [[0.0, 0.0, 1.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.6], [0.0, 0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    depth = np.full((h, w), 0.7, dtype=np.float32)
    depth[60:180, 10:115] = 2.6
    depth[60:180, 205:310] = 4.2

    pts = extract_navigable_points(
        depth,
        k,
        cam_t,
        robot_z=0.0,
        num_rays=3,
        D=np.zeros(4, dtype=np.float64),
        taboo_penalty_fn=lambda gx, gy: -0.45 if gy < 0.0 else 0.0,
        branch_visit_fn=lambda yaw: (3, True) if yaw < 0.0 else (0, False),
    )
    assert len(pts) == 2
    assert pts[0]["marker"] == 1 and pts[0]["goal_xy"][1] > 0.0 and pts[0]["dead_end"] is False
    assert pts[1]["marker"] == 2 and pts[1]["dead_end"] is True and pts[1]["branch_visits"] == 3
    assert pts[1]["taboo_penalty"] == -0.45

    bgr = np.zeros((h, w, 3), dtype=np.uint8)
    vis = annotate_scout_frame(bgr, pts, extra_boxes=[{"bbox_px": (20, 20, 80, 90), "label": "door"}])
    # Green marker (24,185,68) on fresh #1 and red (45,55,225) on DEAD #2.
    assert bool(np.any((vis[:, :, 0] == 24) & (vis[:, :, 1] == 185) & (vis[:, :, 2] == 68)))
    assert bool(np.any((vis[:, :, 0] == 45) & (vis[:, :, 1] == 55) & (vis[:, :, 2] == 225)))


# LocalNavigationScout resolves numbered markers and wakes immediately with loop_detected when all visible branches failed.
def test_scout_resolve_and_loop_wake() -> None:
    from decision.semantic_navigation.agentic_harness import LocalNavigationScout

    h, w = 120, 160
    k = np.array([[130.0, 0.0, 79.5], [0.0, 130.0, 59.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    cam_t = np.array(
        [[0.0, 0.0, 1.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.6], [0.0, 0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    depth = np.full((h, w), 0.8, dtype=np.float32)
    depth[30:95, 10:55] = 2.8
    depth[30:95, 105:150] = 2.9
    bgr = np.zeros((h, w, 3), dtype=np.uint8)

    scout = LocalNavigationScout(min_think_interval_s=0.2, max_think_interval_s=10.0)
    p1 = scout.observe(bgr, depth, k, cam_t, robot_xy=(0.0, 0.0), ts=1.0)
    assert p1.should_think is True and p1.reason == "initial_orientation"
    m1 = scout.resolve_marker(1)
    assert m1 is not None and m1["marker"] == 1
    assert scout.resolve_marker(999) is None

    p2 = scout.observe(
        bgr,
        depth,
        k,
        cam_t,
        robot_xy=(0.05, 0.0),
        ts=1.3,
        branch_visit_fn=lambda _yaw: (2, True),
    )
    assert p2.should_think is True and p2.reason == "loop_detected"


# AgentNavTracker flags 2-step cell reversals as dead ends and produces bounded history + critical warnings.
def test_nav_tracker_loop_and_history() -> None:
    from decision.semantic_navigation.agentic_harness import AgentNavTracker

    tr = AgentNavTracker(cell_size_m=2.0, max_history=4)
    s1 = tr.record_step((0.0, 0.0), (3.0, 0.0), tool="point_to_navigate", label="hall", step=1)
    assert s1["visits"] == 1 and s1["loop_level"] == 0 and s1["warning"] == ""

    s2 = tr.record_step((3.0, 0.0), (0.0, 0.0), tool="point_to_navigate", label="back", step=2)
    assert s2["dead_end"] is True and s2["loop_level"] == 2
    assert "[LOOP_CRITICAL]" in s2["warning"]
    visits, dead = tr.branch_state((0.0, 0.0), 0.0)
    assert visits == 1 and dead is True
    hist = tr.history_block()
    assert hist.startswith("[DECISION_HISTORY]") and len(hist) <= 260
    assert "[LOOP_CRITICAL]" in tr.loop_warning((3.0, 0.0))


# AgentLoop integrates Set-of-Mark Scout, O(1)-bounded [Live Scout View], [DECISION_HISTORY], and [LOOP_CRITICAL].
def test_agent_scout_som_and_history() -> None:
    import asyncio
    import json

    from decision.semantic_navigation.agentic_harness import AgentNavTracker, LocalNavigationScout
    from decision.tasks.agent import AgentLoop

    h, w = 120, 160
    k = np.array([[130.0, 0.0, 79.5], [0.0, 130.0, 59.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    depth = np.full((h, w), 3.0, dtype=np.float32)
    bgr = np.zeros((h, w, 3), dtype=np.uint8)
    state_ref = {"x": 0.0, "y": 0.0, "ts": 1.0}
    prompts: list[list[dict]] = []

    def _ctx() -> dict:
        return {
            "robot_x": state_ref["x"],
            "robot_y": state_ref["y"],
            "robot_z": 0.0,
            "robot_yaw": 0.0,
            "camera_image": bgr,
            "depth_image": depth,
            "camera_intrinsics": k,
            "camera_distortion": np.array([0.02, -0.01, 0.0, 0.0], dtype=np.float64),
            "visible_boxes": [{"bbox_px": (10, 10, 40, 50), "label": "chair"}],
            "ts": state_ref["ts"],
            "nav_status": "idle",
        }

    def _nav_to(x: float, y: float) -> str:
        state_ref["x"] = float(x)
        state_ref["y"] = float(y)
        state_ref["ts"] += 0.5
        return json.dumps({"ok": True, "goal_xy": [x, y]})

    class _SomVisionLLM:
        supports_vision = True

        def __init__(self) -> None:
            self.n = 0

        async def chat_with_tools(self, messages, tools=None):
            del tools
            self.n += 1
            prompts.append(list(messages))
            if self.n == 1:
                return {"tool_calls": [{"id": "s1", "type": "function", "function": {"name": "navigate_to", "arguments": '{"x": 3.0, "y": 0.0}'}}]}
            if self.n == 2:
                return {"tool_calls": [{"id": "s2", "type": "function", "function": {"name": "navigate_to", "arguments": '{"x": 0.0, "y": 0.0}'}}]}
            return {"tool_calls": [{"id": "s3", "type": "function", "function": {"name": "done", "arguments": '{"summary": "checked", "success": true}'}}]}

    loop = AgentLoop(
        _SomVisionLLM(),
        {"navigate_to": _nav_to},
        [],
        _ctx,
        max_steps=5,
        scout=LocalNavigationScout(min_think_interval_s=0.2, max_think_interval_s=0.4),
        scout_poll_s=0.0,
        nav_tracker=AgentNavTracker(),
    )
    st = asyncio.run(loop.run("inspect corridor"))
    assert st.completed is True
    assert len(st.decision_history) == 2
    assert any("[LOOP_CRITICAL]" in w for w in st.loop_warnings)
    last_msgs = prompts[-1]
    assert sum(1 for m in last_msgs if m.get("role") == "system" and str(m.get("content", "")).startswith("[SCOUT ")) == 1
    assert sum(1 for m in last_msgs if m.get("role") == "system" and str(m.get("content", "")).startswith("[DECISION_HISTORY]")) == 1
    live_views = [
        m for m in last_msgs
        if m.get("role") == "user"
        and isinstance(m.get("content"), list)
        and any(isinstance(p, dict) and str(p.get("text", "")).startswith("[Live Scout View]") for p in m["content"])
    ]
    assert len(live_views) == 1


# MetacognitiveMonitor detects repeated back-and-forth corridor oscillations with rate-limited cooldown.
def test_meta_oscillation_detect() -> None:
    from decision.semantic_navigation.metacognition import MetacognitiveMonitor

    meta = MetacognitiveMonitor()
    meta.observe_pose((float("nan"), 0.0), ts=1.0)
    # Straight + single turn-back do not trigger oscillation.
    for x, t in ((0.0, 1.0), (0.02, 1.2), (1.2, 2.0), (2.5, 3.0), (0.1, 4.5)):
        meta.observe_pose((x, 0.0), ts=t)
    assert meta.diagnose_oscillation(ts=5.0) is None

    # Second excursion >= min_span_m returning within radius_m triggers oscillation.
    meta.observe_pose((2.4, 0.0), ts=6.0)
    diag = meta.diagnose_oscillation(ts=6.5)
    assert diag is not None
    assert diag["kind"] == "oscillation"
    assert diag["reason"] == "vln_oscillation_detected"
    assert diag["reversals"] >= 2
    assert len(diag["center_xy"]) == 2
    assert diag["ts"] == 6.5
    # Cooldown prevents back-to-back spam; reset_trip clears pose ring.
    assert meta.diagnose_oscillation(ts=7.0) is None
    meta.reset_trip()
    assert meta.diagnose_oscillation(ts=20.0) is None


# Cruise tick (should_think=False) with reordered markers must not overwrite shown marker IDs or timestamp.
def test_scout_cruise_keeps_markers() -> None:
    from decision.semantic_navigation.agentic_harness import LocalNavigationScout

    h, w = 120, 160
    k = np.array([[130.0, 0.0, 79.5], [0.0, 130.0, 59.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    cam_t = np.array(
        [[0.0, 0.0, 1.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.6], [0.0, 0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    depth_a = np.full((h, w), 0.7, dtype=np.float32)
    depth_a[30:95, 10:55] = 4.2
    depth_a[30:95, 105:150] = 2.4
    depth_b = np.full((h, w), 0.7, dtype=np.float32)
    depth_b[30:95, 10:55] = 2.1
    depth_b[30:95, 105:150] = 4.6
    bgr = np.zeros((h, w, 3), dtype=np.uint8)

    scout = LocalNavigationScout(min_think_interval_s=1.0, max_think_interval_s=10.0)
    p1 = scout.observe(bgr, depth_a, k, cam_t, robot_xy=(0.0, 0.0), ts=1.0)
    assert p1.should_think is True
    shown_1 = scout.resolve_marker(1)
    assert shown_1 is not None and shown_1["goal_xy"][1] > 0.0 and scout.last_marker_ts == 1.0

    p_cruise = scout.observe(bgr, depth_b, k, cam_t, robot_xy=(0.4, 0.0), ts=1.2)
    assert p_cruise.should_think is False and p_cruise.reason == "cruise_follow_plan"
    assert p_cruise.markers and p_cruise.markers[0]["goal_xy"][1] < 0.0
    assert scout.resolve_marker(1) == shown_1
    assert scout.last_marker_ts == 1.0


# Urgent urgent_world_delta wakes with should_think=False commit the shown markers so prompt #1 and resolve_marker match.
def test_urgent_wake_commits_markers() -> None:
    import asyncio
    import json

    from decision.semantic_navigation.agentic_harness import LocalNavigationScout, camera_pose_from_robot
    from decision.tasks.agent import AgentLoop

    h, w = 120, 160
    k = np.array([[130.0, 0.0, 79.5], [0.0, 130.0, 59.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    bgr = np.zeros((h, w, 3), dtype=np.uint8)
    depth_a = np.full((h, w), 0.7, dtype=np.float32)
    depth_a[30:95, 10:55] = 4.2
    depth_a[30:95, 105:150] = 2.4
    depth_b = np.full((h, w), 0.7, dtype=np.float32)
    depth_b[30:95, 10:55] = 2.1
    depth_b[30:95, 105:150] = 4.6

    frames = [
        {
            "robot_x": 0.0, "robot_y": 0.0, "robot_z": 0.0, "robot_yaw": 0.0,
            "visible_objects": "none", "nav_status": "EXECUTING",
            "camera_image": bgr, "depth_image": depth_a, "camera_intrinsics": k,
            "cam_to_world": camera_pose_from_robot((0.0, 0.0, 0.0, 0.0)), "ts": 10.0,
        },
        {
            "robot_x": 0.1, "robot_y": 0.0, "robot_z": 0.0, "robot_yaw": 0.0,
            "visible_objects": "chair", "nav_status": "FAILED",
            "camera_image": bgr, "depth_image": depth_b, "camera_intrinsics": k,
            "cam_to_world": camera_pose_from_robot((0.1, 0.0, 0.0, 0.0)), "ts": 10.4,
        },
    ]
    idx_ref = {"i": 0}
    seen: list[tuple[str, dict | None]] = []
    scout = LocalNavigationScout(min_think_interval_s=2.0, max_think_interval_s=20.0)

    def _ctx() -> dict:
        return frames[min(idx_ref["i"], len(frames) - 1)]

    class _UrgentLLM:
        supports_vision = True

        async def chat_with_tools(self, messages, tools=None):
            del tools
            scout_msg = next(
                (str(m.get("content", "")) for m in reversed(messages) if m.get("role") == "system" and str(m.get("content", "")).startswith("[SCOUT ")),
                "",
            )
            seen.append((scout_msg, scout.resolve_marker(1)))
            if len(seen) == 1:
                idx_ref["i"] = 1
                return {"tool_calls": [{"id": "u1", "type": "function", "function": {"name": "query_world_map", "arguments": "{}"}}]}
            return {"tool_calls": [{"id": "u2", "type": "function", "function": {"name": "done", "arguments": '{"summary":"ok","success":true}'}}]}

    loop = AgentLoop(
        _UrgentLLM(),
        {"query_world_map": lambda: json.dumps({"ok": True})},
        [],
        _ctx,
        max_steps=4,
        scout=scout,
        scout_poll_s=0.0,
    )
    st = asyncio.run(loop.run("go"))
    assert st.completed is True and len(seen) == 2
    msg2, res2 = seen[1]
    assert "reason=urgent_world_delta" in msg2 and res2 is not None
    gxy = res2["goal_xy"]
    assert f"xy=({gxy[0]:.1f},{gxy[1]:.1f})" in msg2
    assert gxy[1] < 0.0 and scout.last_marker_ts == 10.4


# Pre-dispatch rejections (depth_unavailable / stale_scout_marker) stay in audit without triggering branch_visits or LOOP_WARNING.
def test_pre_reject_skips_nav_tracker() -> None:
    import asyncio
    import json

    from decision.semantic_navigation.agentic_harness import AgentNavTracker
    from decision.tasks.agent import AgentLoop

    tracker = AgentNavTracker()
    audit: list[dict] = []
    prompts: list[list[dict]] = []
    replies = iter([
        json.dumps({"ok": False, "error": "depth_unavailable"}),
        json.dumps({"ok": False, "error": "stale_scout_marker"}),
    ])

    class _PreRejLLM:
        async def chat_with_tools(self, messages, tools=None):
            del tools
            prompts.append(list(messages))
            if len(prompts) <= 2:
                return {"tool_calls": [{"id": f"r{len(prompts)}", "type": "function", "function": {"name": "point_to_navigate", "arguments": '{"marker": 1}'}}]}
            return {"tool_calls": [{"id": "d", "type": "function", "function": {"name": "done", "arguments": '{"summary":"aborted","success":false}'}}]}

    loop = AgentLoop(
        _PreRejLLM(),
        {"point_to_navigate": lambda **_kw: next(replies)},
        [],
        lambda: {"robot_x": 0.0, "robot_y": 0.0, "robot_yaw": 0.0, "nav_status": "IDLE"},
        max_steps=5,
        audit_sink=audit,
        nav_tracker=tracker,
    )
    st = asyncio.run(loop.run("move"))
    assert st.completed is True
    assert sum(1 for e in audit if e["tool_name"] == "point_to_navigate") == 2
    assert st.decision_history == []
    assert st.loop_warnings == []
    assert tracker.branch_state((0.0, 0.0), 0.0) == (0, False)
    assert not any(
        str(m.get("content", "")).startswith(("[LOOP_WARNING]", "[LOOP_CRITICAL]", "[DECISION_HISTORY]"))
        for m in prompts[-1]
    )


# GuideController monitoring frames (commit_markers=False) never overwrite shown Scout markers.
def test_guide_monitor_keeps_markers() -> None:
    from decision.semantic_navigation.agentic_harness import LocalNavigationScout, camera_pose_from_robot
    from decision.semantic_navigation.guide_controller import GuideController
    from decision.semantic_navigation.scene_memory import OnlineSceneMemory

    h, w = 120, 160
    k = np.array([[130.0, 0.0, 79.5], [0.0, 130.0, 59.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    bgr = np.zeros((h, w, 3), dtype=np.uint8)
    depth_a = np.full((h, w), 0.7, dtype=np.float32)
    depth_a[30:95, 10:55] = 4.2
    depth_a[30:95, 105:150] = 2.4
    depth_b = np.full((h, w), 0.7, dtype=np.float32)
    depth_b[30:95, 10:55] = 2.1
    depth_b[30:95, 105:150] = 4.6

    scout = LocalNavigationScout(min_think_interval_s=0.1, max_think_interval_s=10.0)
    p1 = scout.observe(bgr, depth_a, k, camera_pose_from_robot((0.0, 0.0, 0.0, 0.0)), robot_xy=(0.0, 0.0), ts=1.0)
    assert p1.should_think is True
    shown_1 = scout.resolve_marker(1)
    assert shown_1 is not None and shown_1["goal_xy"][1] > 0.0

    # Even when should_think=True directly with commit_markers=False, shown markers remain unchanged.
    p2 = scout.observe(
        bgr, depth_b, k, camera_pose_from_robot((0.0, 0.0, 0.0, 0.0)),
        robot_xy=(0.0, 0.0), ts=1.5, commit_markers=False,
    )
    assert p2.should_think is True and p2.markers[0]["goal_xy"][1] < 0.0
    assert scout.resolve_marker(1) == shown_1 and scout.last_marker_ts == 1.0

    # Shared Scout inside GuideController.step_escort passes commit_markers=False as well.
    mem = OnlineSceneMemory()
    mem.seed_layout_metadata({"rooms": [{"name": "hall", "center": [4.0, 0.0]}]}, ts=1.0)
    guide = GuideController(scout=scout)
    guide.start_guide("hall", mem, (0.0, 0.0, 0.0, 0.0), ts=2.0)
    guide.step_escort(
        (0.2, 0.0, 0.0, 0.0), ts=3.0, companion_distance_m=1.0,
        memory=mem, bgr=bgr, depth=depth_b, K=k, cam_to_world=camera_pose_from_robot((0.2, 0.0, 0.0, 0.0)),
    )
    assert scout.resolve_marker(1) == shown_1 and scout.last_marker_ts == 1.0


# Semantic/order rejections never create DEAD branches, and track_nav=False leaves _active_tracker=None.
def test_semantic_reject_no_dead_end() -> None:
    import asyncio
    import json

    from decision.semantic_navigation.agentic_harness import AgentNavTracker, LocalNavigationScout
    from decision.tasks.agent import AgentLoop

    tracker = AgentNavTracker()
    audit: list[dict] = []
    prompts: list[list[dict]] = []

    class _OrderRejectLLM:
        async def chat_with_tools(self, messages, tools=None):
            del tools
            prompts.append(list(messages))
            if len(prompts) == 1:
                return {"tool_calls": [{"id": "o1", "type": "function", "function": {"name": "navigate_to_object", "arguments": '{"target":"chair"}'}}]}
            return {"tool_calls": [{"id": "d1", "type": "function", "function": {"name": "done", "arguments": '{"summary":"done","success":true}'}}]}

    loop = AgentLoop(
        _OrderRejectLLM(),
        {"navigate_to_object": lambda **_kw: json.dumps({"success": False, "reason": "target_out_of_order"})},
        [],
        lambda: {"robot_x": 0.0, "robot_y": 0.0, "robot_yaw": 0.0, "nav_status": "IDLE"},
        max_steps=4,
        audit_sink=audit,
        nav_tracker=tracker,
    )
    st = asyncio.run(loop.run("find chair"))
    assert st.completed is True
    assert any(e["tool_name"] == "navigate_to_object" for e in audit)
    assert st.decision_history == [] and st.loop_warnings == []
    assert tracker.branch_state((0.0, 0.0), 0.0) == (0, False)
    assert not any(
        str(m.get("content", "")).startswith(("[LOOP_WARNING]", "[LOOP_CRITICAL]", "[DECISION_HISTORY]"))
        for m in prompts[-1]
    )

    # track_nav=False completely disables tracker creation, history/warnings, and branch_visit_fn.
    prompts_off: list[list[dict]] = []
    pose_ref = {"x": 0.0}

    def _move_x(x: float, y: float) -> str:
        pose_ref["x"] = float(x)
        return json.dumps({"ok": True, "goal_xy": [x, y]})

    class _BaselineLLM:
        async def chat_with_tools(self, messages, tools=None):
            del tools
            prompts_off.append(list(messages))
            n = len(prompts_off)
            if n == 1:
                return {"tool_calls": [{"id": "m1", "type": "function", "function": {"name": "navigate_to", "arguments": '{"x":3.0,"y":0.0}'}}]}
            if n == 2:
                return {"tool_calls": [{"id": "m2", "type": "function", "function": {"name": "navigate_to", "arguments": '{"x":0.0,"y":0.0}'}}]}
            return {"tool_calls": [{"id": "md", "type": "function", "function": {"name": "done", "arguments": '{"summary":"base","success":true}'}}]}

    k = np.array([[130.0, 0.0, 79.5], [0.0, 130.0, 59.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    depth = np.full((120, 160), 3.0, dtype=np.float32)
    base_loop = AgentLoop(
        _BaselineLLM(),
        {"navigate_to": _move_x},
        [],
        lambda: {"robot_x": pose_ref["x"], "robot_y": 0.0, "robot_yaw": 0.0, "depth_image": depth, "camera_intrinsics": k, "ts": float(len(prompts_off) + 1)},
        max_steps=5,
        scout=LocalNavigationScout(min_think_interval_s=0.1, max_think_interval_s=0.2),
        scout_poll_s=0.0,
        track_nav=False,
    )
    st_off = asyncio.run(base_loop.run("baseline"))
    assert st_off.completed is True and base_loop._active_tracker is None
    assert st_off.decision_history == [] and st_off.loop_warnings == []
    assert not any(
        str(m.get("content", "")).startswith(("[LOOP_WARNING]", "[LOOP_CRITICAL]", "[DECISION_HISTORY]"))
        for m in prompts_off[-1]
    )


# Refreshing [SCOUT ...] after camera loss removes stale prior [Live Scout View] images cleanly.
def test_stale_live_view_pruned() -> None:
    import asyncio
    import json

    from decision.semantic_navigation.agentic_harness import LocalNavigationScout, camera_pose_from_robot
    from decision.tasks.agent import AgentLoop

    k = np.array([[130.0, 0.0, 79.5], [0.0, 130.0, 59.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    depth = np.full((120, 160), 3.0, dtype=np.float32)
    bgr = np.zeros((120, 160, 3), dtype=np.uint8)
    frames = [
        {
            "robot_x": 0.0, "robot_y": 0.0, "robot_z": 0.0, "robot_yaw": 0.0,
            "visible_objects": "none", "nav_status": "EXECUTING",
            "camera_image": bgr, "depth_image": depth, "camera_intrinsics": k,
            "cam_to_world": camera_pose_from_robot((0.0, 0.0, 0.0, 0.0)), "ts": 1.0,
        },
        {
            "robot_x": 0.2, "robot_y": 0.0, "robot_z": 0.0, "robot_yaw": 0.0,
            "visible_objects": "none", "nav_status": "FAILED",
            "camera_image": None, "depth_image": depth, "camera_intrinsics": k,
            "cam_to_world": camera_pose_from_robot((0.2, 0.0, 0.0, 0.0)), "ts": 1.4,
        },
    ]
    step_ref = {"i": 0}
    prompts: list[list[dict]] = []

    class _DegradeLLM:
        supports_vision = True

        async def chat_with_tools(self, messages, tools=None):
            del tools
            prompts.append(list(messages))
            if len(prompts) == 1:
                step_ref["i"] = 1
                return {"tool_calls": [{"id": "d1", "type": "function", "function": {"name": "query_world_map", "arguments": "{}"}}]}
            return {"tool_calls": [{"id": "d2", "type": "function", "function": {"name": "done", "arguments": '{"summary":"ok","success":true}'}}]}

    loop = AgentLoop(
        _DegradeLLM(),
        {"query_world_map": lambda: json.dumps({"ok": True})},
        [],
        lambda: frames[min(step_ref["i"], len(frames) - 1)],
        max_steps=4,
        scout=LocalNavigationScout(min_think_interval_s=2.0, max_think_interval_s=20.0),
        scout_poll_s=0.0,
    )
    st = asyncio.run(loop.run("check view"))
    assert st.completed is True and len(prompts) == 2

    def _live_count(msgs: list[dict]) -> int:
        return sum(
            1 for m in msgs
            if m.get("role") == "user" and isinstance(m.get("content"), list)
            and any(isinstance(p, dict) and str(p.get("text", "")).startswith("[Live Scout View]") for p in m["content"])
        )

    assert _live_count(prompts[0]) == 1
    assert _live_count(prompts[1]) == 0


# Native state=="rejected" admission failures stay audited without incrementing branch_visits or [LOOP_WARNING].
def test_rejected_state_no_branch() -> None:
    import asyncio
    import json

    from decision.semantic_navigation.agentic_harness import AgentNavTracker
    from decision.tasks.agent import AgentLoop

    tracker = AgentNavTracker()
    audit: list[dict] = []
    prompts: list[list[dict]] = []
    rejected_payload = json.dumps({
        "owned": True,
        "terminal": True,
        "success": False,
        "state": "rejected",
        "reason": "control_mode_not_autonomy",
    })

    class _RejectedLLM:
        async def chat_with_tools(self, messages, tools=None):
            del tools
            prompts.append(list(messages))
            if len(prompts) <= 2:
                return {"tool_calls": [{"id": f"j{len(prompts)}", "type": "function", "function": {"name": "navigate_to", "arguments": '{"x": 2.0, "y": 0.0}'}}]}
            return {"tool_calls": [{"id": "d", "type": "function", "function": {"name": "done", "arguments": '{"summary":"rejected","success":false}'}}]}

    loop = AgentLoop(
        _RejectedLLM(),
        {"navigate_to": lambda **_kw: rejected_payload},
        [],
        lambda: {"robot_x": 0.0, "robot_y": 0.0, "robot_yaw": 0.0, "nav_status": "IDLE"},
        max_steps=5,
        audit_sink=audit,
        nav_tracker=tracker,
    )
    st = asyncio.run(loop.run("move"))
    assert st.completed is True
    assert sum(1 for e in audit if e["tool_name"] == "navigate_to") == 2
    assert st.decision_history == [] and st.loop_warnings == []
    assert tracker.branch_state((0.0, 0.0), 0.0) == (0, False)
    assert not any(
        str(m.get("content", "")).startswith(("[LOOP_WARNING]", "[LOOP_CRITICAL]", "[DECISION_HISTORY]"))
        for m in prompts[-1]
    )


# Raw low-ray obstacle distance is preserved in min_clearance_m so acute low obstacles (<0.45m) trigger accurately.
def test_low_ray_raw_min_clearance() -> None:
    from decision.semantic_navigation.agentic_harness import LocalNavigationScout, camera_pose_from_robot

    h, w = 120, 160
    k = np.array([[130.0, 0.0, 79.5], [0.0, 130.0, 59.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    depth = np.full((h, w), 3.0, dtype=np.float32)
    depth[int(round(h * 0.58)) :, :] = 0.32
    bgr = np.zeros((h, w, 3), dtype=np.uint8)
    cam_t = camera_pose_from_robot((0.0, 0.0, 0.0, 0.0))

    scout = LocalNavigationScout()
    pkt = scout.observe(bgr, depth, k, cam_t, robot_xy=(0.0, 0.0), ts=1.0)
    assert pkt.min_clearance_m is not None and pkt.min_clearance_m <= 0.35

