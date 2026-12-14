"""Point to a particular region and refine a historical answer around its capture."""

from __future__ import annotations

import json
from types import SimpleNamespace

from fastapi import FastAPI
from fastapi.testclient import TestClient

from decision.modules.agent_planner import AgentPlannerModule
from gateway.mcp_server import MCPServerModule
from gateway.routes.commands import register_command_routes
from tests.decision.test_scene_changes import desk, reopen
from tests.decision.test_scene_changes import planner as planner


def test_reopen_omitted_frame(planner):
    # Another cup enters and leaves in the same visit. Its arrival preserves photo 2.
    mem = planner.world_memory
    for i, centres in enumerate(((130,), (130, 180), (130,), ()), 1):
        planner.record_view_snapshot(desk(100.0, i, *centres))
    assert [v.sequence for v in mem.snapshots] == [1, 2, 3, 4]
    left = mem.snapshots[0].regions[0].site
    page = mem.recall("杯子", site=left)
    assert [v["sequence"] for v in page["views"]] == [1, 3, 4]
    assert page["evidence"][0]["retained"] == {"detections": 3, "reviews": 1, "key_frames": 3}
    expanded = mem.recall("杯子", site=left, all_frames=True)
    assert expanded["all_frames"] and expanded["total_frames"] == 4
    assert [v["sequence"] for v in expanded["views"]] == [1, 2, 3, 4]
    assert expanded["evidence"] == page["evidence"]
    # All four frames share a simulator clock tick. A timestamp cutoff alone leaks frame 4.
    args = {"site": left, "snapshot_id": "snap_03"}
    earlier = mem.recall("杯子", relative="before", **args)
    assert [v["sequence"] for v in earlier["views"]] == [1, 2]
    assert earlier["evidence"][0]["observed_sequence"] == 2
    assert "change_window" not in earlier["evidence"][0]
    through = mem.recall("杯子", relative="through", **args)
    assert [v["sequence"] for v in through["views"]] == [1, 3]
    full = mem.recall("杯子", relative="through", all_frames=True, **args)
    assert [v["sequence"] for v in full["views"]] == [1, 2, 3]
    assert full["evidence"][0]["retained"] == {"detections": 3, "reviews": 0, "key_frames": 2}
    assert "change_window" not in full["evidence"][0]
    assert through["evidence"][0]["state"] == "seen"
    later = mem.recall("杯子", relative="after", **args)
    assert [v["sequence"] for v in later["views"]] == [4]
    assert later["evidence"][0]["state"] == "clear"
    assert "change_window" not in later["evidence"][0]
    assert mem.recall("杯子", snapshot_id="snap_04", relative="after")["views"] == []


def test_choose_cup(planner):
    mem = planner.world_memory
    for seq, centres in enumerate(((130, 180), (180,), (130, 180)), 1):
        planner.record_view_snapshot(desk(100.0 + seq, seq, *centres))
    left, right = (o.site for o in mem.snapshots[0].regions)
    page = mem.recall("cup", relative="after", snapshot_id="snap_01")
    assert {e["site"] for e in page["evidence"]} == {left, right}
    assert page["total_frames"] == 2
    for site, states in [(left, ["clear"]), (right, ["seen", "seen"])]:
        follow = mem.recall("", site=site, snapshot_id="snap_01", relative="after")
        assert [e["site"] for e in follow["evidence"]] == [site]
        assert [v["events"][0]["state"] for v in follow["views"]] == states
        assert all(v["ts"] > 101 for v in follow["views"])
    photo = mem.recall("cup", snapshot_id="snap_01", as_of=102)
    assert photo["as_of"] == 102 and photo["views"][0]["subjects"][0]["site"] == left
    assert mem.recall("", relative="before")["error"] == "snapshot_required"
    assert mem.recall("", relative="near", snapshot_id="snap_01")["error"] == "invalid_relative"
    assert (
        mem.recall("", relative="after", snapshot_id="snap_01", similar_to="snap_02")["error"]
        == "choose_timeline_or_similarity"
    )


def test_interactive_reference(planner):
    commands = []
    planner.nav_command.subscribe(commands.append)
    agent = AgentPlannerModule(llm_backend="mock")
    mcp = MCPServerModule()
    modules = {"SemanticPlannerModule": planner}
    agent.on_system_modules(modules)
    mcp.on_system_modules(modules)
    app = FastAPI()
    register_command_routes(app, SimpleNamespace(_all_modules={"AgentPlannerModule": agent}))
    path = "/api/v1/agent/memory"
    try:
        planner.record_view_snapshot(desk(101.0, 1, 130, 180))
        initial = agent._tool_query_memory("杯子")
        photo = initial["views"][0]
        left, right = (s["site"] for s in photo["subjects"])
        assert photo["subjects"][0]["box"] == [114, 94, 146, 140]
        assert photo["image_rect"] == [0, 0, 320, 240]
        with TestClient(app) as client:
            params = dict(snapshot_id=photo["snapshot_id"], site=left, relative="after")
            assert client.get(path, params=params).json()["views"] == []
            # The original chat message is unchanged. The second request sees new evidence.
            planner.record_view_snapshot(desk(102.0, 2, 180))
            response = client.get(path, params=params)
            assert response.status_code == 200 and response.headers["Cache-Control"] == "no-store"
            args = dict(snapshot_id=photo["snapshot_id"], site=left, detail=True)
            detail = client.get(path, params=args).json()
            assert detail == json.loads(mcp.query_memory("", **args)) == agent._tool_query_memory("", **args)
            assert detail["detail"]["size"] == [32, 46]
            assert "events" not in detail["views"][0]
            review = client.get(path, params={**args, "snapshot_id": "snap_02"})
            assert review.status_code == 400 and review.json()["detail"]["reason"] == "region_unavailable"
            current = response.json()
            assert current == json.loads(mcp.query_memory("", **params)) == agent._tool_query_memory("", **params)
            assert current["evidence"][0]["state"] == "clear"
            complete = dict(**params, all_frames=True)
            expanded = client.get(path, params=complete).json()
            assert expanded == json.loads(mcp.query_memory("", **complete)) == agent._tool_query_memory("", **complete)
            assert expanded["all_frames"] and expanded["evidence"][0]["retained"]["detections"] == 0
            assert all(r["state"] == "seen" for r in initial["evidence"])
            assert current["views"][0]["subjects"][0]["site"] == right
            other = client.get(path, params={**params, "site": right}).json()
            assert other["evidence"][0]["state"] == "seen"
            assert client.get(path, params={**params, "as_of": 101}).json()["views"] == []
            assert client.get(path, params={**params, "site": "another-site"}).status_code == 404
            assert client.get(path, params={**params, "relative": "around"}).status_code == 400
            assert client.get(path, params={"site": left}).status_code == 422
            planner.world_memory.bind_context(("new", "map-a", 2))
            assert client.get(path, params=params).status_code == 404
        assert not commands and agent._active_run is None
    finally:
        agent.stop()


def test_all_frame_pages(tmp_path):
    planner, writer = reopen(tmp_path, "test-session")
    try:
        for seq in range(1, 10):
            centres = (130, 180) if seq % 2 == 0 else (130,)
            planner.record_view_snapshot(desk(100 + seq, seq, *centres))
        site = planner.world_memory.snapshots[0].regions[0].site
    finally:
        planner.stop()
        writer.stop()

    planner, writer = reopen(tmp_path, "later")
    try:
        mem = planner.world_memory
        args = dict(snapshot_id="snap_09", site=site, since=102, relative="before", all_frames=True)
        page = mem.recall("cup", **args)
        assert page["total_frames"] == 7 and len(page["views"]) == 6
        rest = mem.recall("cup", after=page["next_after"], **args)
        assert "next_after" not in rest and page["evidence"] == rest["evidence"]
        assert [v["sequence"] for v in page["views"] + rest["views"]] == list(range(2, 9))
        assert all(v["archived"] and len(v["events"]) == 1 for v in page["views"] + rest["views"])
    finally:
        planner.stop()
        writer.stop()


def test_reference_after_eviction(tmp_path):
    from tests.decision.test_agent_world_harness import _obs_msg

    old, writer = reopen(tmp_path, "test-session")
    try:
        for i, centres in enumerate(((130,), (130, 180), (130,), ()), 1):
            old.record_view_snapshot(desk(100.0, i, *centres))
        for i in range(5, 55):
            old.record_view_snapshot(_obs_msg(100.0 + i, i, rx=float(i)))
        assert old.world_memory.snapshots[0].sequence > 4
    finally:
        old.stop()
        writer.stop()
    new, writer = reopen(tmp_path, "another-day")
    try:
        mem = new.world_memory
        rows = mem.recall("cup", snapshot_id="snap_03", relative="before")
        assert [v["sequence"] for v in rows["views"]] == [1, 2]
        assert all(v["archived"] for v in rows["views"])
        assert not mem.nodes
        mem.bind_context(("another-day", "map-a", 2))
        assert mem.recall("cup", snapshot_id="snap_03", relative="before")["error"] == "snapshot_unavailable"
    finally:
        new.stop()
        writer.stop()
