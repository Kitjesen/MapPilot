"""Operator statements cite detections without changing the camera record."""

import json
import sqlite3
from types import SimpleNamespace

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient

from decision.tasks.conversation import ConversationStore
from decision.tasks.sdk_agent import TurnResult
from gateway.mcp_server import MCPServerModule
from gateway.routes.commands import register_command_routes
from tests.decision.test_agent_conversations import agent as agent
from tests.decision.test_agent_conversations import submit, wait_approval, wait_turn
from tests.decision.test_region_recall import record, red
from tests.decision.test_scene_changes import desk
from tests.decision.test_scene_changes import planner as planner
from tests.decision.test_search_memory import tour


@pytest.mark.parametrize("permission,approved", [("read_only", None), ("default", False), ("default", True)])
def test_visual_note_approval(agent, planner, monkeypatch, permission, approved):
    agent.on_system_modules({"SemanticPlannerModule": planner})
    for seq, centres in enumerate(((130, 180), (180,), (180, 130)), 1):
        planner.record_view_snapshot(desk(100.0 + seq, seq, *centres))
    memory = planner.world_memory
    before = memory.recall("cup", timeline=True)
    first, other = (obj.site for obj in memory.snapshots[0].regions)
    last = next(obj.site for obj in memory.snapshots[-1].regions if obj.site != other)
    one = {"snapshot_id": "snap_01", "site": first}
    two = {"snapshot_id": "snap_03", "site": last}
    args = {
        **one,
        "other_snapshot_id": "snap_03",
        "other_site": last,
        "layer": "episodic",
        "content": "这两个框里的是同一只杯子。",
    }
    monkeypatch.setenv("LINGTU_ROBOT_ID", "desk-robot")
    store = agent._conversation_store()
    calls = []

    async def runner(invoke_tool, tools, **kwargs):
        specs = {t["function"]["name"]: t["function"]["parameters"]["properties"] for t in tools}
        assert args.keys() <= specs["remember_robot_memory"].keys()
        assert not one.keys() & specs["remember_bot_memory"].keys()
        for index, (tool, params) in enumerate(calls):
            result = await invoke_tool(tool, params, f"call-{index}")
            responses.append(result)
        return TurnResult("reply", "记录核对完成。", [])

    responses = []
    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    calls.extend([("read_robot_memory", one), ("remember_robot_memory", args)])
    cid = agent.create_conversation()["conversation_id"]
    receipt = agent.submit_conversation_message(cid, "save", "请记住我对这两张照片的说明。", permission_mode=permission)
    if approved is not None:
        approval = wait_approval(agent, cid)
        assert approval["arguments"]["other_site"] == last and approval["arguments"]["site"] == first
        assert not store.read_robot_memory(owner_id="desk-robot")["memories"]
        agent.decide_conversation_approval(cid, approval["approval_id"], approved)
    turn = wait_turn(agent, cid, receipt["turn_id"])
    assert not turn.get("run_id") and agent._active_run is None
    assert memory.recall("cup", timeline=True) == before
    if not approved:
        assert turn["state"] == "failed"
        assert json.loads(responses[1])["reason"] == ("permission_read_only" if approved is None else "approval_denied")
        assert not store.read_robot_memory(owner_id="desk-robot")["memories"]
        return

    assert turn["state"] == "completed" and not responses[0]["memories"]
    note = responses[1]["memory"]
    assert note["source"] == "operator" and note["owner_id"] == "desk-robot"
    assert note["confidence"] is None and note["layer"] == "episodic"
    refs = note["visual_refs"]
    assert refs["turn_id"] == receipt["turn_id"]
    assert refs["views"][0]["box"] == [114, 94, 146, 140]
    assert refs["map_id"] == "map-a" and refs["map_content_epoch"] == 1
    assert [(v["snapshot_id"], v["site"], v["sequence"]) for v in refs["views"]] == [
        ("snap_01", first, 1),
        ("snap_03", last, 3),
    ]

    # A different region in the same photo has no such statement.
    follow = agent.create_conversation()["conversation_id"]
    responses.clear()
    calls[:] = [("read_robot_memory", ref) for ref in (one, two, {**one, "site": other})]
    assert submit(agent, follow, "read", "核对我的说明", permission_mode="read_only")["state"] == "completed"
    assert [r["memories"] for r in responses] == [[note], [note], []]
    assert not store.read_robot_memory(owner_id="another-robot")["memories"]
    calls[:] = [
        ("forget_robot_memory", {"memory_id": note["id"], "old_content": note["content"]}),
        ("read_robot_memory", one),
        ("read_robot_memory", two),
    ]
    responses.clear()
    assert submit(agent, follow, "forget", "请撤回这条说明", permission_mode="full_access")["state"] == "completed"
    assert responses[0]["removed"] and not responses[1]["memories"] and not responses[2]["memories"]
    assert memory.recall("cup", timeline=True) == before


def test_review_cannot_be_cited(agent, planner, monkeypatch):
    for seq, centres in enumerate(((130,), ()), 1):
        planner.record_view_snapshot(desk(100.0 + seq, seq, *centres))
    agent.on_system_modules({"SemanticPlannerModule": planner})
    site = planner.world_memory.snapshots[0].regions[0].site
    note = dict(content="这里有我的杯子。", layer="episodic", snapshot_id="snap_01", site=site)
    results = []

    async def runner(invoke_tool, **kwargs):
        for i, extra in enumerate(
            (
                {"other_snapshot_id": "snap_02", "other_site": site},
                {"other_snapshot_id": "snap_03", "other_site": site},
                {"other_site": site},
                {"layer": "spatial"},
            )
        ):
            results.append(await invoke_tool("remember_robot_memory", {**note, **extra}, f"note-{i}"))
        return TurnResult("reply", "未保存。", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    cid = agent.create_conversation()["conversation_id"]
    assert submit(agent, cid, "save", "记录说明", permission_mode="full_access")["state"] == "completed"
    assert [r["error"] for r in results] == [
        "region_unavailable",
        "snapshot_unavailable",
        "include_snapshot_id_and_site",
        "visual_note_requires_episodic",
    ]
    assert not agent._conversation_store().read_robot_memory()["memories"]


def test_existing_notes(tmp_path):
    path = tmp_path / "prior.sqlite"
    db = sqlite3.connect(path)
    db.executescript("""
        CREATE TABLE robot_memories (
            id TEXT PRIMARY KEY, layer TEXT, content TEXT, source TEXT, confidence REAL,
            created_at REAL, updated_at REAL, expires_at REAL, archived INTEGER, domain TEXT, owner_id TEXT
        );
        INSERT INTO robot_memories VALUES ('prior','episodic','上次见过红杯','operator',NULL,1,1,NULL,0,'robot','default');
    """)
    db.close()
    store = ConversationStore(path)
    try:
        prior = store.read_robot_memory()["memories"][0]
        assert prior["content"] == "上次见过红杯" and "visual_refs" not in prior
        store.remember_robot_memory(layer="episodic", content="后来看到了两个杯子")
        assert len(store.read_robot_memory()["memories"]) == 2
    finally:
        store.close()


def test_note_reopen(planner, tmp_path):
    mem = planner.world_memory
    for seq in range(1, 5):
        obs = desk(100.0 + seq, seq, 130, visible=seq != 2)
        if seq == 2:
            obs.depth.data.fill(1.0)
        planner.record_view_snapshot(obs)
    mem.finish_visit()
    site = mem.snapshots[0].regions[0].site
    refs = mem.sighting_refs([("snap_01", site), ("snap_03", site)])
    path = tmp_path / "old.sqlite"
    store = ConversationStore(path)
    saved = store.remember_robot_memory(layer="episodic", content="我换过杯子", visual_refs=refs)["memory"]
    store.close()
    reader = ConversationStore(path)
    try:
        for number in (1, 3, 4):
            query = mem.sighting_refs([(f"snap_{number:02d}", site)])
            assert reader.read_robot_memory(visual_refs=query)["memories"] == ([saved] if number != 4 else [])
        for different in ({"map_content_epoch": 2}, {"map_id": "map-b"}):
            assert not reader.read_robot_memory(visual_refs={**refs, **different})["memories"]
        # Editing a report cannot turn it into a sensor measurement.
        edited = reader.update_robot_memory(
            memory_id=saved["id"],
            old_content=saved["content"],
            content="换过一次杯子",
            source="sensor",
            confidence=0.95,
        )
        assert edited["memory"]["source"] == "operator" and edited["memory"]["confidence"] is None
        assert edited["memory"]["visual_refs"] == refs
        reader.forget_robot_memory(memory_id=saved["id"], old_content=edited["memory"]["content"])
        assert not reader.read_robot_memory(visual_refs=refs)["memories"]
    finally:
        reader.close()


def test_search_interfaces(agent, planner, monkeypatch):
    modules = {"AgentPlannerModule": agent, "SemanticPlannerModule": planner}
    agent.on_system_modules(modules)
    mcp = MCPServerModule()
    mcp.on_system_modules({**modules, "MCPServerModule": mcp})
    commands = []
    planner.nav_command.subscribe(commands.append)
    tour(planner.world_memory)
    app = FastAPI()
    register_command_routes(app, SimpleNamespace(_all_modules=modules))
    expected = agent.plan_search("cup")
    tool = next(t for t in mcp._tool_list if t["name"] == "plan_search")
    assert tool["annotations"]["readOnlyHint"]
    assert mcp._tool_registry["plan_search"]("cup") == expected
    with TestClient(app) as client:
        response = client.get("/api/v1/agent/search-plan", params={"target": "cup"})
        assert response.status_code == 200 and response.json() == expected
        assert response.headers["cache-control"] == "no-store"

    results = []

    async def runner(invoke_tool, tools, **kwargs):
        assert "plan_search" in {tool["function"]["name"] for tool in tools}
        plan = await invoke_tool("plan_search", {"target": "cup"}, "first")
        results.append(plan)
        next_step = plan["decision"]
        results.append(await invoke_tool(next_step["tool"], next_step["arguments"], "read"))
        return TurnResult("reply", "上次看见杯子的照片是 snap_05。", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    cid = agent.create_conversation()["conversation_id"]
    turn = submit(agent, cid, "review", "先看看以前见过的杯子。", permission_mode="read_only")
    assert turn["state"] == "completed"
    assert results[0] == expected and results[1]["views"][0]["snapshot_id"] == "snap_05"
    assert not commands and agent._active_run is None


def test_identity_feedback(agent, planner, monkeypatch):
    agent.on_system_modules({"SemanticPlannerModule": planner})
    memory = planner.world_memory
    record(memory, 1, ("old", red), ts=10)
    record(memory, 2, ("new", red), ("twin", red), ts=86500)
    pair = dict(snapshot_id="snap_01", site="old", other_snapshot_id="snap_02", other_site="new")
    reverse = dict(snapshot_id="snap_02", site="new", other_snapshot_id="snap_01", other_site="old")
    before = memory.recall("cup", timeline=True)
    baseline = agent.plan_search("cup", **pair)
    assert baseline["decision"]["action"] == "ask_user"
    monkeypatch.setenv("LINGTU_ROBOT_ID", "lab")
    responses = []
    calls = []

    async def runner(invoke_tool, tools, **kwargs):
        specs = {t["function"]["name"]: t["function"]["parameters"]["properties"] for t in tools}
        assert "identity_relation" in specs["remember_robot_memory"]
        assert "identity_relation" not in specs["remember_bot_memory"]
        for i, (tool, params) in enumerate(calls):
            responses.append(await invoke_tool(tool, params, f"f-{i}"))
        return TurnResult("reply", "已核对。", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    cid = agent.create_conversation()["conversation_id"]
    note = dict(layer="episodic", identity_relation="same", content="我认得杯柄上的划痕，这是同一只。")
    calls.extend([
        ("remember_robot_memory", {**note, "snapshot_id": "snap_01", "site": "old"}),
        ("remember_robot_memory", {**note, **pair}),
    ])
    assert submit(agent, cid, "same", "请记住是同一只。", permission_mode="full_access")["state"] == "completed"
    assert responses[0]["error"] == "identity_requires_pair"
    saved = responses[1]["memory"]
    assert saved["visual_refs"]["identity_relation"] == "same"
    assert saved["source"] == "operator"
    guided = agent.plan_search("cup", **pair)
    assert guided["identity"] == baseline["identity"]
    assert not guided["confirmed"] and guided["decision"]["reason"] == "operator_same"
    assert guided["decision"]["arguments"]["snapshot_id"] == "snap_02"
    old = {"snapshot_id": "snap_01", "site": "old"}
    assert agent.plan_search("cup", **old)["decision"] == guided["decision"]
    assert agent.plan_search("cup", **reverse)["feedback"][0]["id"] == saved["id"]
    assert not agent.plan_search("cup", **{**pair, "other_site": "twin"})["feedback"]
    monkeypatch.setenv("LINGTU_ROBOT_ID", "other")
    assert agent.plan_search("cup", **pair)["decision"]["action"] == "ask_user"
    monkeypatch.setenv("LINGTU_ROBOT_ID", "lab")

    calls[:] = [("remember_robot_memory", {**note, **reverse, "content": "是两只杯子。", "identity_relation": "different"})]
    assert submit(agent, cid, "different", "再记录另一种说法。", permission_mode="full_access")["state"] == "completed"
    other = responses[-1]["memory"]
    conflict = agent.plan_search("cup", **pair)
    assert conflict["decision"]["reason"] == "operator_conflict" and len(conflict["feedback"]) == 2
    assert agent.plan_search("cup", **old)["decision"]["reason"] == "operator_conflict"

    for record_id, reason in ((saved, "operator_different"), (other, "uncertain_lookalike")):
        calls[:] = [("forget_robot_memory", {"memory_id": record_id["id"], "old_content": record_id["content"]})]
        turn = submit(agent, cid, record_id["id"], "请撤回这条。", permission_mode="full_access")
        assert turn["state"] == "completed" and agent.plan_search("cup", **pair)["decision"]["reason"] == reason
        if reason == "operator_different":
            assert agent.plan_search("cup", **old)["excluded"] == [{"snapshot_id": "snap_02", "site": "new"}]
    assert agent.plan_search("cup", **pair) == baseline
    assert memory.recall("cup", timeline=True) == before
    assert agent._active_run is None


def test_changed_feedback(agent, planner, monkeypatch):
    monkeypatch.setenv("LINGTU_ROBOT_ID", "bench")
    agent.on_system_modules({"SemanticPlannerModule": planner})
    memory = planner.world_memory
    record(memory, 1, ("left", red), ("right", red))
    refs = memory.sighting_refs([("snap_01", "left"), ("snap_01", "right")])
    args = dict(snapshot_id="snap_01", site="left", other_snapshot_id="snap_01", other_site="right")
    store = agent._conversation_store()
    note = store.remember_robot_memory(
        owner_id="bench", layer="episodic", content="这是同一个杯子", identity_relation="same", visual_refs=refs,
    )["memory"]
    report = agent.plan_search("cup", **args)
    assert report["decision"]["reason"] == "co_visible_conflict"
    assert report["identity"]["state"] == "distinct_co_visible"
    changed = store.update_robot_memory(
        memory_id=note["id"], old_content=note["content"], content="我认错了，是两只", identity_relation="different",
    )["memory"]
    assert agent.plan_search("cup", **args)["feedback"][0]["relation"] == "different"
    store.update_robot_memory(memory_id=changed["id"], old_content=changed["content"], content="我拿不准。")
    assert not agent.plan_search("cup", **args)["feedback"]
