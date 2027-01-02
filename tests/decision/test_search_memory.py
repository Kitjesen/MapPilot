"""Search decisions use measured visits, action receipts and explicitly cited feedback."""

from __future__ import annotations

import json
import math
import queue
import threading
import time

import numpy as np
import pytest

from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.scene_memory import FrameObject
from decision.tasks.robot_memory import robot_owner
from runtime.msgs.nav import NavigationGoalState, NavigationGoalStatus
from tests.decision.test_agent_world_harness import _obs_msg
from tests.decision.test_incidental_memory import session as session
from tests.decision.test_region_recall import attach, blue, record, red
from tests.decision.test_scene_changes import reopen


def capture(memory, tick, place="", *, x=0.0, review="", generation=1):
    regions = ()
    reviews = ()
    pos = (x + 1.0, 0.0, 0.8)
    if review:
        reviews = ({
            "label": "cup", "site": place, "state": review, "object_position": list(pos),
            "observed_ts": float(tick - 1), "observed_sequence": tick - 1, "colour": "red",
        },)
    elif place:
        regions = (FrameObject(ObjectTarget(place, "cup", pos), 0.93, (50, 70, 92, 135), colour="red", site=place),)
    return memory.record_snapshot(
        np.full((180, 240, 3), (8, 20, 210), dtype=np.uint8), x, 0, 0.8, 0, ts=float(tick), sequence=tick,
        labels=("cup",) if regions else (), objects=tuple(r.target for r in regions),
        regions=regions, reviews=reviews, source_generation=generation, changed=True,
    )


def tour(memory):
    for tick in (1, 3, 5):
        capture(memory, tick, "shelf")
        capture(memory, tick + 1, x=6)
    for tick in range(7, 17):
        capture(memory, tick, "desk", x=6, generation=1 if tick < 12 else 2)


def test_independent_visits(tmp_path):
    planner, writer = reopen(tmp_path, "first")
    try:
        memory = planner.world_memory
        tour(memory)
        shelf, desk = memory.location_history("杯子")
        assert shelf["site"] == "shelf" and shelf["visits"] == 3
        assert shelf["examples"] == ["snap_01", "snap_03", "snap_05"]
        assert shelf["sessions"] == 1 and shelf["last_seen_ts"] == 5
        assert desk["site"] == "desk" and desk["visits"] == 1 and desk["detections"] == 10
        for tick in range(17, 69):
            capture(memory, tick, x=8)
    finally:
        planner.stop()
        writer.stop()

    planner, writer = reopen(tmp_path, "second")
    try:
        memory = planner.world_memory
        assert memory.location_history("cup") == [shelf, desk]
        capture(memory, 86_400, "shelf")
        updated = memory.location_history("cup")[0]
        assert updated["visits"] == 4 and updated["sessions"] == 2
        capture(memory, 86_401, "shelf", review="clear")
        first, past = memory.location_history("cup")
        assert first["site"] == "desk"
        assert past["state"] == "clear" and past["visits"] == 4 and past["review_snapshot_id"] == "snap_70"
        assert memory.location_history("cup", as_of=86_400)[0] == updated
        assert not memory.nodes
    finally:
        planner.stop()
        writer.stop()


def test_search_decisions(session):
    planner, agent, commands = session
    memory = planner.world_memory
    tour(memory)
    result = agent.plan_search("杯子")
    step = result["decision"]
    assert step["action"] == "review_photo" and step["reason"] == "repeat_visits"
    assert step["tool"] == "query_memory" and not step["requires_authorization"]
    assert step["arguments"] == {"text": "杯子", "site": "shelf", "snapshot_id": "snap_05", "detail": True}
    photo = agent._tool_query_memory(**step["arguments"])
    assert photo["views"][0]["sequence"] == 5
    assert photo["image_data_url"].startswith("data:image/jpeg")
    revisit = agent.plan_search("杯子", snapshot_id="snap_05", site="shelf")["decision"]
    assert revisit["tool"] == "find_object" and revisit["requires_authorization"]
    assert revisit["arguments"] == {
        "target": "杯子", "snapshot_id": "snap_05", "reference": {"snapshot_id": "snap_05", "site": "shelf"},
    }
    capture(memory, 17, "shelf", review="clear")
    result = agent.plan_search("杯子")
    assert result["decision"]["arguments"]["site"] == "desk"
    assert result["locations"][1]["review_snapshot_id"] == "snap_17"
    capture(memory, 18, "desk", x=6, review="blocked")
    result = agent.plan_search("杯子", snapshot_id="snap_16", site="desk")
    assert result["decision"]["action"] == "inspect_alternate_view"
    assert result["decision"]["requires_authorization"]
    assert "snapshot_id" not in result["decision"]["arguments"]
    assert result["decision"]["arguments"]["reference"] == {"snapshot_id": "snap_16", "site": "desk"}
    assert not commands.goals and agent._active_run is None


def test_failed_view_changes_plan(session):
    planner, agent, commands = session
    memory = planner.world_memory
    tour(memory)
    workers = queue.Queue()

    def blocked(*_):
        workers.put(threading.current_thread())
        return {"feasible": False, "reason": "no_path"}

    commands.preview_plan = blocked
    hint = agent.plan_search("cup")["decision"]["arguments"]["snapshot_id"]
    planner.submit_owned_instruction("find cup", "stalled", snapshot_id=hint)
    planner.observation._deliver(_obs_msg(time.time(), 1, rx=6))
    worker = workers.get(timeout=2)
    worker.join(timeout=2)
    assert not worker.is_alive()
    report = agent.plan_search("杯子", run_id="stalled")
    assert report["attempts"][0]["events"][-1]["reason"] == "no_path"
    assert report["decision"]["arguments"]["site"] == "desk"
    assert report["decision"]["reason"] == "previous_view_failed"
    assert report["locations"][0]["state"] == "seen"
    assert not commands.goals

    # A failure is attached to the old observation, not a permanent property of a place.
    latest = capture(memory, int(time.time()) + 1, "shelf")
    assert agent.plan_search("cup")["decision"]["arguments"]["snapshot_id"] == latest.snapshot_id


def test_exact_pair(session):
    planner, agent, _ = session
    memory = planner.world_memory
    record(memory, 1, ("desk", red), ts=100)
    record(memory, 2, ("shelf", red), ts=86_500)
    record(memory, 3, ("desk", red), ("shelf", red), ts=86_600)
    pair = {"snapshot_id": "snap_01", "site": "desk", "other_snapshot_id": "snap_02", "other_site": "shelf"}
    report = agent.plan_search("cup", **pair)
    assert report["identity"]["state"] == "uncertain_lookalike"
    assert report["decision"]["action"] == "ask_user"
    assert not report["confirmed"]
    together = agent.plan_search("cup", **{**pair, "snapshot_id": "snap_03", "other_snapshot_id": "snap_03"})
    assert together["identity"]["state"] == "distinct_co_visible"
    assert together["decision"]["arguments"]["snapshot_id"] == "snap_03"
    assert together["decision"]["action"] == "show_co_visible_frame"
    same_site = agent.plan_search("cup", **{**pair, "other_snapshot_id": "snap_03", "other_site": "desk"})
    assert same_site["identity"]["state"] == "uncertain_lookalike"
    assert not same_site["identity"]["is_proven"]
    assert agent._active_run is None


def test_prefer_another_view(session):
    planner, agent, commands = session
    memory = planner.world_memory
    # All three photos show the same site. Facing it from the side leaves some occlusion.
    for tick, (x, y) in enumerate(((0, 1), (1, 0), (0, -1)), 1):
        obj = FrameObject(ObjectTarget("mug", "cup", (0.0, 0.0, 0.8)), 0.95, (50, 80, 92, 135), site="mug")
        memory.record_snapshot(
            np.full((180, 240, 3), 50, dtype=np.uint8), x, y, 0.8, math.atan2(-y, -x),
            ts=tick, sequence=tick, labels=("cup",), objects=(obj.target,), regions=(obj,), changed=True,
        )
    memory.record_snapshot(
        np.full((180, 240, 3), 90, dtype=np.uint8), 0, -1, 0.8, math.pi / 2, ts=4, sequence=4,
        reviews=({"site": "mug", "label": "cup", "state": "blocked", "object_position": [0, 0, 0.8],
                  "observed_ts": 3, "observed_sequence": 3},), changed=True,
    )
    plan = agent.plan_search("cup", snapshot_id="snap_03", site="mug")
    assert plan["decision"]["action"] == "inspect_alternate_view"
    assert plan["decision"]["arguments"] == {
        "target": "cup", "snapshot_id": "snap_01", "reference": {"snapshot_id": "snap_03", "site": "mug"},
    }
    assert plan["viewpoint"]["separation_deg"] == 180
    assert plan["viewpoint"]["blocked_by"] == "snap_04"
    assert plan["viewpoint"]["complement"]["snapshot_id"] == "snap_02"
    assert plan["viewpoint"]["complement"]["separation_deg"] == 90
    assert plan["decision"]["requires_authorization"]
    # The next decision avoids redispatching the rejected viewpoint.
    attempt = memory.start_attempt("op", "find cup", "cup", "snap_01")
    memory.record_action(attempt, "preview_rejected", snapshot_id="snap_01", reason="no_path")
    plan = agent.plan_search("cup", snapshot_id="snap_03", site="mug")
    assert plan["decision"]["arguments"]["snapshot_id"] == "snap_02"
    assert plan["viewpoint"]["separation_deg"] == 90
    assert "complement" not in plan["viewpoint"]
    assert not commands.goals and agent._active_run is None


def test_opposite_surfaces(session):
    planner, agent, _ = session
    memory = planner.world_memory
    for tick, (eye_y, sites) in enumerate((
        (1.0, (("rear", 0.05), ("far", 0.4))),
        (1.5, (("twin", 0.08),)),
        (-1.0, (("front", -0.05), ("twin", 0.08))),
    ), 1):
        observed = tuple(
            FrameObject(ObjectTarget("", "cup", (0.0, y, 0.82)), 0.91, (30, 40, 60, 70), site=site)
            for site, y in sites
        )
        memory.record_snapshot(
            np.zeros((120, 180, 3), dtype=np.uint8), 0, eye_y, 1.1, math.atan2(-eye_y, 0),
            ts=tick, sequence=tick, labels=("cup",), regions=observed, changed=True,
        )
    memory.record_snapshot(
        np.zeros((120, 180, 3), dtype=np.uint8), 0, -1, 1.1, math.pi / 2, ts=4, sequence=4,
        reviews=({"site": "front", "label": "cup", "state": "blocked", "object_position": [0, -0.05, 0.82],
                  "observed_ts": 3, "observed_sequence": 3},), changed=True,
    )
    plan = agent.plan_search("cup", snapshot_id="snap_03", site="front")
    assert plan["decision"]["arguments"]["snapshot_id"] == "snap_01"
    assert plan["decision"]["arguments"]["reference"] == {"snapshot_id": "snap_03", "site": "front"}
    assert plan["viewpoint"]["site"] == "rear"
    assert plan["viewpoint"]["basis"] == "overlapping_observations"
    assert {p["site"] for p in plan["locations"]} == {"rear", "front", "twin", "far"}
    assert memory.alternate_view("front", {"snap_01"}) is None


@pytest.mark.parametrize("instruction", ["find cup", "find a red cup", "帮我找红色杯子"])
@pytest.mark.asyncio
async def test_agent_starts_with_history(session, instruction):
    planner, agent, commands = session
    memory = planner.world_memory
    tour(memory)
    trace = memory.start_attempt("old-run", "find cup", "cup", "snap_05")
    memory.record_action(trace, "preview_rejected", snapshot_id="snap_05", reason="no_path")
    memory.record_action(trace, "cancelled", reason="operator_ended_search")
    if instruction != "find cup":
        record(memory, 17, ("newer-blue", blue), ts=17)
    prompts = []

    class Reader:
        supports_vision = True

        async def chat_with_tools(self, messages, tools=None):
            prompts.append((messages[0]["content"], [t["function"]["name"] for t in tools]))
            return {"tool_calls": [{
                "id": "done", "type": "function", "function": {
                    "name": "done", "arguments": '{"summary":"no fresh observation","success":false}',
                },
            }]}

    agent._llm_client = Reader()
    run = agent._new_run(instruction)
    await agent._run_agent_loop(run.instruction, run=run)
    first, tools = prompts[0]
    assert "plan_search" in tools
    assert "old-run" in first and "no_path" in first and "previous_view_failed" in first
    assert "operator_ended_search" in first and "snap_05" in first
    assert "snap_16" in first and "base64" not in first
    assert not run.object_confirmed and not commands.goals


def test_search_by_example(session):
    planner, agent, commands = session
    memory = planner.world_memory
    attach(memory)
    record(memory, 1, ("example", red), ts=1)
    capture(memory, 2, "example", review="clear")
    record(memory, 3, ("closest", red), ts=3)
    record(memory, 4, ("newest", (14, 20, 182)), ts=4)
    anchor = {"snapshot_id": "snap_01", "site": "example"}
    plan = agent.plan_search("cup", **anchor)
    assert memory.location_history("cup")[0]["site"] == "newest"
    assert [r["site"] for r in plan["locations"]] == ["closest", "example", "newest"]
    assert plan["decision"]["reason"] == "visual_candidate"
    assert plan["decision"]["arguments"]["site"] == "closest"
    assert not plan["confirmed"] and not plan["decision"]["requires_authorization"]
    assert plan["candidates"][0]["image_score"] > plan["candidates"][1]["image_score"]
    store = agent._conversation_store()
    refs = memory.sighting_refs([("snap_01", "example"), ("snap_03", "closest")])
    note = store.remember_robot_memory(
        owner_id=robot_owner(), layer="episodic", content="第三张里是另一只杯子。",
        visual_refs=refs, identity_relation="different",
    )["memory"]
    revised = agent.plan_search("cup", **anchor)
    assert revised["decision"]["arguments"]["site"] == "newest"
    assert revised["candidates"][0]["site"] == "closest"
    assert revised["excluded"] == [{"snapshot_id": "snap_03", "site": "closest"}]
    store.forget_robot_memory(memory_id=note["id"], old_content=note["content"])
    assert agent.plan_search("cup", **anchor) == plan
    assert not commands.goals


def test_late_cancel_receipt(session):
    planner, _, _ = session
    events = queue.Queue()
    planner.nav_command.subscribe(lambda raw: events.put(json.loads(raw)))
    planner.observation._deliver(_obs_msg(time.time() - 0.1, 1))
    planner.submit_owned_instruction("find cup", "errand", snapshot_id="snap_01")
    planner.observation._deliver(_obs_msg(time.time(), 2, rx=5))
    goal = events.get(timeout=2)
    assert planner.cancel_owned_instruction("errand", "operator_stop")
    assert events.get(timeout=2)["action"] == "cancel"
    first, = planner.world_memory.recall_attempts(run_id="errand")
    assert first["events"][-1]["state"] == "cancel_requested"
    assert first["events"][-1]["reason"] == "operator_stop"
    planner.submit_owned_instruction("find cup", "errand", snapshot_id="snap_01")
    planner.navigation_goal_status._deliver(NavigationGoalStatus(
        ts=time.time(), frame_id="map", boot_id="b1", sequence=1, goal_epoch=1,
        task_id=goal["task_id"], request_id=goal["request_id"], state=NavigationGoalState.CANCELLED,
        reason="native_cancelled",
    ))
    second, first = planner.world_memory.recall_attempts(run_id="errand")
    assert second["attempt_id"] != first["attempt_id"]
    assert second["events"][-1]["state"] == "requested"
    assert first["events"][-1]["state"] == "cancelled"
    assert first["events"][-1]["reason"] == "native_cancelled"
    assert not planner.owned_instruction_status("errand")["terminal"]


def desk_visits(memory):
    for tick, cup_site in ((1, "one"), (3, "two"), (5, "three")):
        table = FrameObject(ObjectTarget("", "desk", (1, 0, 0.7)), 1.0, (5, 60, 160, 90), site="table")
        mug = FrameObject(ObjectTarget("", "cup", (1, 0, 0.8)), 1.0, (50, 35, 80, 62), site=cup_site)
        memory.record_snapshot(
            np.zeros((120, 180, 3), dtype=np.uint8), 0, 0, 0.8, 0, ts=tick, sequence=tick,
            labels=("cup", "desk"), regions=(table, mug), changed=True,
        )
        if tick < 5:
            memory.record_snapshot(
                np.zeros((120, 180, 3), dtype=np.uint8), 5, 0, 0.8, math.pi, ts=tick+1, sequence=tick+1,
                reviews=({"site": cup_site, "state": "clear", "label": "cup", "object_position": [1, 0, 0.8],
                          "observed_ts": tick, "observed_sequence": tick},), changed=True,
            )


def test_cold_visit_order(tmp_path):
    planner, writer = reopen(tmp_path, "morning")
    try:
        memory = planner.world_memory
        desk_visits(memory)
        original = memory.location_history("cup")
        for tick in range(6, 61):
            capture(memory, tick, x=7)
    finally:
        planner.stop()
        writer.stop()
    reader, writer = reopen(tmp_path, "evening")
    try:
        restored = reader.world_memory.location_history("cup")
        assert restored[0]["support"]["examples"] == ["snap_01", "snap_03", "snap_05"]
        assert restored == original
        assert not reader.world_memory.nodes
    finally:
        reader.stop()
        writer.stop()


def test_support_history(session):
    planner, agent, commands = session
    memory = planner.world_memory
    desk_visits(memory)
    # These are three distinct occupancies of a common surface and a more recent one-off elsewhere.
    capture(memory, 6, "other", x=6)
    report = agent.plan_search("cup")
    first = report["locations"][0]
    assert first["site"] == "three" and first["visits"] == 1
    assert first["support"] == {
        "site": "table", "label": "desk", "visits": 3, "examples": ["snap_01", "snap_03", "snap_05"],
    }
    assert report["decision"]["reason"] == "repeat_support"
    assert report["decision"]["arguments"]["snapshot_id"] == "snap_05"
    assert memory.location_history("cup", as_of=1)[0]["support"]["visits"] == 1
    capture(memory, 7, "three", review="clear")
    assert agent.plan_search("cup")["decision"]["arguments"]["snapshot_id"] == "snap_06"
    assert not commands.goals


def test_review_next_candidates(session):
    planner, agent, _ = session
    memory = planner.world_memory
    attach(memory)
    record(memory, 1, ("example", red), ts=1)
    capture(memory, 2, "example", review="clear")
    for i, colour in enumerate((red, (15, 22, 185), (15, 30, 170), (20, 40, 160)), 3):
        record(memory, i, (f"other-{i}", colour), ts=i)
    old = dict(snapshot_id="snap_01", site="example")
    first = agent.plan_search("cup", **old)
    for row in first["candidates"]:
        pair = [("snap_01", "example"), (row["snapshot_id"], row["site"])]
        agent._conversation_store().remember_robot_memory(
            owner_id=robot_owner(), layer="episodic", content="这不是我要找的那只。",
            visual_refs=memory.sighting_refs(pair), identity_relation="different",
        )
    step = agent.plan_search("cup", **old)["decision"]
    assert step["reason"] == "additional_candidates" and not step["requires_authorization"]
    next_page = agent._tool_query_memory(**step["arguments"])
    assert len(next_page["views"]) == 1
    assert next_page["views"][0]["match"]["site"] not in {s["site"] for s in first["candidates"]}


def test_prior_mismatch(session):
    planner, agent, commands = session
    memory = planner.world_memory
    capture(memory, 1, "shelf")
    capture(memory, 2, "desk", x=6)
    attempt = memory.start_attempt("errand", "find red cup", "red cup")
    memory.record_action(
        attempt, "reviewed", task_id="t1", snapshot_id="snap_02", site="desk", timestamp=2,
        verdict="mismatch", reason="wrong material",
    )
    memory.record_action(attempt, "mismatch", task_id="t1", site="desk", reason="wrong material")
    retry = agent.plan_search("red cup")
    assert retry["decision"]["reason"] == "previous_mismatch"
    assert retry["decision"]["arguments"]["site"] == "shelf"
    assert retry["locations"][0]["state"] == "seen"
    # The rejection was specific to the original request. A new sighting reopens the case.
    assert agent.plan_search("cup")["decision"]["arguments"]["site"] == "desk"
    capture(memory, 3, "desk", x=6)
    assert agent.plan_search("red cup")["decision"]["arguments"]["snapshot_id"] == "snap_03"
    assert not commands.goals


def test_paired_sightings(session):
    planner, agent, commands = session
    memory = planner.world_memory
    attach(memory)
    record(memory, 1, ("front", red), ts=1)
    capture(memory, 2, "front", review="clear")
    record(memory, 3, ("back", blue), ("twin", red), ts=3)
    capture(memory, 4, "back", review="clear")
    # Only one record explains both sides. A third object was in frame with the back.
    record(memory, 5, ("match", red), ts=5)
    record(memory, 6, ("match", blue), ts=6)
    record(memory, 7, ("lookalike", red), ts=7)
    record(memory, 8, ("twin", blue), ts=8)
    anchor = dict(snapshot_id="snap_01", site="front")
    original = agent.plan_search("cup", **anchor)
    assert original["decision"]["arguments"]["site"] == "lookalike"
    assert "multi_view" not in original
    notes = agent._conversation_store()
    refs = memory.sighting_refs([("snap_01", "front"), ("snap_03", "back")])
    note = notes.remember_robot_memory(
        owner_id=robot_owner(), layer="episodic", content="这是同一只杯子的两面。",
        visual_refs=refs, identity_relation="same",
    )["memory"]
    plan = agent.plan_search("cup", **anchor)
    assert plan["decision"]["reason"] == "multi_view_candidate"
    assert plan["decision"]["arguments"] == dict(text="cup", site="match", snapshot_id="snap_05", detail=True)
    assert plan["candidates"] == original["candidates"]
    assert plan["multi_view"]["references"] == [anchor, {"snapshot_id": "snap_03", "site": "back"}]
    best, other = plan["multi_view"]["candidates"]
    assert [best["site"], other["site"]] == ["match", "lookalike"]
    assert best["snapshot_ids"] == ["snap_05", "snap_06"]
    assert best["scores"] == pytest.approx([1, 1], abs=1e-5)
    assert best["image_score"] > other["image_score"]
    reverse = agent.plan_search("cup", site="back", snapshot_id="snap_03")
    assert reverse["decision"]["arguments"]["site"] == "match"
    assert not plan["confirmed"] and not plan["decision"]["requires_authorization"]
    notes.forget_robot_memory(memory_id=note["id"], old_content=note["content"], owner_id=robot_owner())
    assert agent.plan_search("cup", **anchor) == original
    assert not commands.goals and agent._active_run is None


def test_index_only_advice(session, tmp_path, monkeypatch):
    from memory.modules.temporal import TemporalMemoryModule

    planner, agent, commands = session
    memory = planner.world_memory
    archive = TemporalMemoryModule(save_dir=str(tmp_path))
    archive.setup()
    archive.start()
    memory.use_history(archive, "review")
    try:
        record(memory, 1, ("front", red), ts=1)
        capture(memory, 2, "front", review="clear")
        record(memory, 3, ("match", red), ts=3)
        record(memory, 4, ("removed", blue), ts=4)
        capture(memory, 5, "removed", review="clear")
    finally:
        archive.stop()

    reader, writer = reopen(tmp_path, "next")
    try:
        agent.on_system_modules({"SemanticPlannerModule": reader})
        current = reader.world_memory
        attach(current)
        page = current.recall("cup", similar_to="snap_01", site="front", relative="after")
        assert len(page["image_data_urls"]) == 3
        with monkeypatch.context() as patch:
            patch.setattr(current, "_region_photo", lambda *args: pytest.fail("The index already has the visual features"))
            advice = agent.plan_search("cup", snapshot_id="snap_01", site="front")
        assert [(v["site"], v["state"]) for v in advice["candidates"]] == [("match", "seen"), ("removed", "clear")]
        assert [v["image_score"] for v in advice["candidates"]] == [v["image_score"] for v in page["views"]]
        image = agent._tool_query_memory(**advice["decision"]["arguments"])
        assert image["image_data_url"] == page["image_data_urls"][1]
        assert not commands.goals and not current.nodes
    finally:
        reader.stop()
        writer.stop()


def test_three_references(session):
    planner, agent, commands = session
    memory = planner.world_memory
    attach(memory)
    green = (0, 221, 0)
    for tick, site, shade in ((1, "front", red), (3, "back", blue), (5, "base", green)):
        record(memory, tick, (site, shade), ts=tick)
        capture(memory, tick + 1, site, review="clear")
    for tick, (place, shade) in enumerate((
        ("complete", red), ("complete", blue), ("complete", green),
        ("twin", red), ("twin", green), ("double", blue), ("double", red),
    ), 7):
        record(memory, tick, (place, shade), ts=tick)
    # The most recent unrelated labels should not crowd the actual evidence out of the report.
    for tick in range(14, 26):
        record(memory, tick, (f"late-{tick}", (110, 96, 132)), ts=tick)
    notes = agent._conversation_store()
    front, back, base = ("snap_01", "front"), ("snap_03", "back"), ("snap_05", "base")

    def save(a, b, relation):
        return notes.remember_robot_memory(
            owner_id=robot_owner(), layer="episodic", content="核对实物的不同角度。",
            visual_refs=memory.sighting_refs([a, b]), identity_relation=relation,
        )["memory"]

    def forget(note):
        notes.forget_robot_memory(memory_id=note["id"], old_content=note["content"], owner_id=robot_owner())

    args = dict(snapshot_id=front[0], site=front[1])
    original = agent.plan_search("cup", **args)
    save(front, back, "same")
    pair = agent.plan_search("cup", **args)
    assert pair["decision"]["arguments"]["site"] == "double"
    third = save(base, front, "same")
    current = agent.plan_search("cup", **args)
    assert current["decision"]["arguments"]["site"] == "complete"
    assert current["candidates"] == pair["candidates"] == original["candidates"]
    assert {v["site"] for v in current["locations"][:2]} == {"complete", "front"}
    evidence = current["multi_view"]
    assert [v["site"] for v in evidence["references"]] == ["front", "base", "back"]
    best = evidence["candidates"][0]
    assert best["snapshot_ids"] == ["snap_07", "snap_09", "snap_08"]
    assert best["scores"] == pytest.approx([1, 1, 1], abs=1e-5)
    # A direct correction between the additional views must be resolved before pooling them.
    clash = save(base, back, "different")
    conflict = agent.plan_search("cup", **args)
    assert conflict["decision"]["reason"] == "operator_conflict"
    assert "multi_view" not in conflict and clash["id"] in {n["id"] for n in conflict["feedback"]}
    forget(clash)
    assert agent.plan_search("cup", **args) == current
    forget(third)
    assert agent.plan_search("cup", **args) == pair
    assert not commands.goals and not current["confirmed"]
