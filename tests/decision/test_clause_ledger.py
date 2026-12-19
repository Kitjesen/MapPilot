"""Tests for multi-step route clause ledger and Agent integration (Navigent P2)."""

from __future__ import annotations

import json
import time
from types import SimpleNamespace
from unittest.mock import Mock

from decision.modules.agent_planner import AgentPlannerModule
from decision.modules.semantic_planner import SemanticPlannerModule
from decision.semantic_navigation.clause_ledger import ClauseLedger, split_route_clauses
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationState
from tests.decision.test_agent_world_harness import _obs_msg


# Verify CN/EN sequential splitting while preserving 'next to' and single-step tasks.
def test_split_multistep_clauses():
    en = split_route_clauses("First find the bed, then find the chair.")
    assert en == ["First find the bed", "find the chair"]

    next_to = split_route_clauses("Find the chair next to the table, and then enter doorway")
    assert next_to == ["Find the chair next to the table", "enter doorway"]

    cn = split_route_clauses("先穿过门，再上楼梯，最后找椅子")
    assert cn == ["先穿过门", "上楼梯", "找椅子"]

    assert split_route_clauses("find sofa") == ["find sofa"]
    assert split_route_clauses("找到橙色集装箱") == ["找到橙色集装箱"]
    assert ClauseLedger.from_instruction("find sofa") is None
    assert ClauseLedger.from_instruction("找到橙色集装箱") is None


# Reject unknown snapshot citations and record soft warnings when snapshots are omitted.
def test_snapshot_citation_validation():
    ledger = ClauseLedger.from_instruction(
        "go to hall, then find sofa",
        start_pose=(0.0, 0.0, 0.8),
    )
    assert ledger is not None

    bad = ledger.update_clause(
        1,
        "reached",
        robot_pose=(1.0, 0.0, 0.8),
        snapshot_ids=("snap_99",),
        available_snapshot_ids=("snap_01", "snap_02"),
    )
    assert bad["accepted"] is False
    assert bad["reason"] == "invalid_snapshot_ref"
    assert ledger.entries[0].state == "pending"

    no_snap = ledger.update_clause(
        1,
        "seen",
        robot_pose=(0.5, 0.0, 0.8),
        snapshot_ids=(),
        available_snapshot_ids=("snap_01", "snap_02"),
    )
    assert no_snap["accepted"] is True
    assert "missing_visual_evidence" in no_snap["warnings"]

    ok = ledger.update_clause(
        1,
        "reached",
        robot_pose=(1.5, 0.0, 0.8),
        snapshot_ids=("snap_01",),
        available_snapshot_ids=("snap_01", "snap_02"),
        note="hallway reached",
    )
    assert ok["accepted"] is True
    assert ledger.entries[0].evidence_snapshots == ["snap_01"]


# Block doorway/crossing completion when XY displacement is below threshold.
def test_crossing_displacement_guard():
    ledger = ClauseLedger.from_instruction(
        "go through the doorway, then find the sofa",
        start_pose=(0.0, 0.0, 0.87),
    )
    assert ledger is not None

    short = ledger.update_clause(
        1,
        "passed",
        robot_pose=(0.15, 0.05, 0.87),
        snapshot_ids=("snap_01",),
        available_snapshot_ids=("snap_01",),
    )
    assert short["accepted"] is False
    assert short["reason"] == "insufficient_crossing_displacement"
    assert ledger.entries[0].state == "pending"
    assert len(ledger.audit_alerts) == 1

    moved = ledger.update_clause(
        1,
        "passed",
        robot_pose=(0.65, 0.0, 0.87),
        snapshot_ids=("snap_01",),
        available_snapshot_ids=("snap_01",),
    )
    assert moved["accepted"] is True
    assert ledger.entries[0].state == "passed"
    assert ledger.entries[1].anchor_pose == (0.65, 0.0, 0.87)


# Block stair/floor completion on flat elevation and chain anchor poses sequentially.
def test_vertical_progress_guard():
    ledger = ClauseLedger.from_instruction(
        "先穿过门，再上楼梯，最后找椅子",
        start_pose=(0.0, 0.0, 0.0),
    )
    assert ledger is not None and len(ledger.entries) == 3

    c1 = ledger.update_clause(1, "passed", robot_pose=(1.2, 0.0, 0.05))
    assert c1["accepted"] is True
    assert ledger.entries[1].anchor_pose == (1.2, 0.0, 0.05)

    flat = ledger.update_clause(2, "passed", robot_pose=(2.0, 0.0, 0.15))
    assert flat["accepted"] is False
    assert flat["reason"] == "insufficient_vertical_progress"
    assert ledger.entries[1].state == "pending"

    climbed = ledger.update_clause(2, "passed", robot_pose=(2.5, 0.0, 1.40))
    assert climbed["accepted"] is True
    assert ledger.entries[1].state == "passed"
    assert ledger.entries[2].anchor_pose == (2.5, 0.0, 1.40)


# Enforce sequential clause prerequisites and clean boundary rejections.
def test_out_of_order_guard():
    ledger = ClauseLedger.from_instruction(
        "First go through doorway, then find the chair",
        start_pose=(0.0, 0.0, 0.0),
    )
    assert ledger is not None

    early = ledger.update_clause(2, "reached", robot_pose=(2.0, 0.0, 0.0))
    assert early["accepted"] is False
    assert early["reason"] == "prior_clause_unverified"

    bad_id = ledger.update_clause(99, "reached")
    assert bad_id["accepted"] is False
    assert bad_id["reason"] == "clause_not_found"

    bool_id = ledger.update_clause(True, "reached")
    assert bool_id["accepted"] is False
    assert bool_id["reason"] == "clause_not_found"

    bad_state = ledger.update_clause(1, "flying")
    assert bad_state["accepted"] is False
    assert bad_state["reason"] == "invalid_clause_state"


# Verify AgentPlannerModule + WorldTools integration, completion gating, and backwards compat.
def test_agent_ledger_integration(monkeypatch):
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock", max_steps=10)
    agent.setup()

    completed = {"owned": True, "terminal": True, "success": True, "state": "reached"}
    sem = SemanticPlannerModule(map_query=SimpleNamespace(), visual_search=True, allow_live_mapless=True, llm_backend="mock")
    sem.record_view_snapshot(_obs_msg(time.time(), 1, rx=0.0, ry=0.0), landmarks=())
    sem.record_view_snapshot(_obs_msg(time.time(), 2, rx=1.2, ry=0.0), landmarks=())

    mock_planner = SimpleNamespace(
        world_memory=sem.world_memory,
        instruction_revision=lambda: 1,
        submit_owned_pose=lambda pose, instruction, owner, **kw: completed,
        submit_owned_instruction=lambda instr, owner, **kw: {
            **completed, "state": "COMPLETED", "confirmed_target": {"label": instr.removeprefix("find ")},
        },
        owned_instruction_status=lambda owner: completed,
        cancel_owned_instruction=Mock(return_value=True),
    )
    agent.on_system_modules({"SemanticPlannerModule": mock_planner})
    agent.navigation_state._deliver(NavigationState(boot_id="b", map_id="m", sequence=1))

    try:
        # 1. Backward compatibility: an unupdated multi-clause ledger does not break legacy tool flows.
        obs0 = _obs_msg(time.time(), 3, rx=0.0, ry=0.0)
        agent.robot_pose._deliver(obs0.robot_pose)
        compat_calls = iter([
            {"tool_calls": [{"id": "c1", "type": "function", "function": {"name": "find_object", "arguments": '{"target":"bed"}'}}]},
            {"tool_calls": [{"id": "c2", "type": "function", "function": {"name": "find_object", "arguments": '{"target":"chair"}'}}]},
            {"tool_calls": [{"id": "c3", "type": "function", "function": {"name": "done", "arguments": '{"summary":"compat","success":true}'}}]},
        ])

        class _CompatLLM:
            supports_vision = False

            async def chat_with_tools(self, messages, tools=None):
                del messages, tools
                return next(compat_calls)

        agent._llm_client = _CompatLLM()
        agent.run_agent_task("First find the bed, then find the chair.")
        compat_run = agent._active_run
        compat_run.future.result(timeout=3.0)
        assert compat_run.state == "done"

        # 2. Active ledger enforces displacement, contradiction, and all-clauses-completed checks.
        agent.robot_pose._deliver(
            PoseStamped(Pose(Vector3(0.0, 0.0, 0.87), Quaternion.from_yaw(0.0)), frame_id="map", ts=time.time())
        )
        step_counter = {"n": 0}
        refusal_seen: list[str] = []

        class _ScriptedLedgerLLM:
            supports_vision = True

            async def chat_with_tools(self, messages, tools=None):
                del tools
                idx = step_counter["n"]
                step_counter["n"] += 1
                if idx == 0:
                    return {"tool_calls": [{"id": "l1", "type": "function", "function": {"name": "update_clause_state", "arguments": '{"clause_id":1,"state":"passed","evidence_snapshot_ids":["snap_01"]}'}}]}
                if idx == 1:
                    # Simulate physical movement past the door before retrying C1 update.
                    agent.robot_pose._deliver(
                        PoseStamped(Pose(Vector3(1.2, 0.0, 0.87), Quaternion.from_yaw(0.0)), frame_id="map", ts=time.time())
                    )
                    return {"tool_calls": [{"id": "l2", "type": "function", "function": {"name": "find_object", "arguments": '{"target":"chair"}'}}]}
                if idx == 2:
                    return {"tool_calls": [{"id": "l3", "type": "function", "function": {"name": "update_clause_state", "arguments": '{"clause_id":1,"state":"passed","evidence_snapshot_ids":["snap_01"]}'}}]}
                if idx == 3:
                    # Attempt premature done while C2 is still pending -> should be refused.
                    return {"tool_calls": [{"id": "l4", "type": "function", "function": {"name": "done", "arguments": '{"summary":"early","success":true}'}}]}
                if idx == 4:
                    refusal_seen.extend(
                        str(m.get("content", "")) for m in messages if m.get("role") == "tool"
                    )
                    return {"tool_calls": [{"id": "l5", "type": "function", "function": {"name": "update_clause_state", "arguments": '{"clause_id":2,"state":"contradicted","evidence_snapshot_ids":["snap_02"]}'}}]}
                if idx == 5:
                    return {"tool_calls": [{"id": "l6", "type": "function", "function": {"name": "done", "arguments": '{"summary":"bad","success":true}'}}]}
                if idx == 6:
                    refusal_seen.extend(
                        str(m.get("content", "")) for m in messages if m.get("role") == "tool"
                    )
                    return {"tool_calls": [{"id": "l7", "type": "function", "function": {"name": "update_clause_state", "arguments": '{"clause_id":2,"state":"reached","evidence_snapshot_ids":["snap_02"]}'}}]}
                return {"tool_calls": [{"id": "l8", "type": "function", "function": {"name": "done", "arguments": '{"summary":"verified","success":true}'}}]}

        agent._llm_client = _ScriptedLedgerLLM()
        agent.run_agent_task("First pass the door, then find the chair.")
        run = agent._active_run
        assert "clauses=0/2" in agent._agent_context()["memory_context"]
        status = json.loads(agent.get_agent_status())
        assert status["clause_ledger"] is not None
        assert status["clause_ledger"]["total"] == 2

        run.future.result(timeout=4.0)
        assert run.state == "done"
        assert run.clause_ledger is not None
        assert run.clause_ledger.all_completed() is True
        assert any("unverified clauses: C2" in msg for msg in refusal_seen)
        assert any("contradicted" in msg for msg in refusal_seen)
    finally:
        agent.stop()


# Explicit EN/CN comma/and action clauses split cleanly without breaking adjective lists.
def test_split_action_clauses_cn_en() -> None:
    from decision.semantic_navigation.clause_ledger import split_route_clauses

    en = split_route_clauses("walk down the hallway, turn left at the doorway, and find the red, wooden chair")
    assert en == ["walk down the hallway", "turn left at the doorway", "find the red, wooden chair"]

    cn = split_route_clauses("进入走廊，左转走到尽头，找到桌旁的椅子")
    assert cn == ["进入走廊", "左转走到尽头", "找到桌旁的椅子"]

    adj = split_route_clauses("find the large, red, wooden chair")
    assert adj == ["find the large, red, wooden chair"]
