"""A selected object stays fixed when the robot changes viewpoint."""

from __future__ import annotations

import asyncio
import json
import queue
import time
from dataclasses import replace
from types import SimpleNamespace

import pytest

from decision.modules.llm import LLMResponse
from runtime.msgs.geometry import Vector3
from runtime.msgs.nav import NavigationGoalState, NavigationGoalStatus, NavigationState
from runtime.msgs.semantic import Detection3D
from tests.decision.test_agent_world_harness import _obs_msg
from tests.decision.test_agent_world_harness import replay_now as replay_now
from tests.decision.test_incidental_memory import session as session
from tests.decision.test_region_recall import blue, record, red

RIGHT = {"snapshot_id": "snap_01", "site": "second"}


def test_revisit_reference(session):
    planner, agent, commands = session
    record(planner.world_memory, 1, ("first", blue), ("second", red))
    plan = agent.plan_search("杯子", **RIGHT)
    assert plan["decision"]["arguments"] == {"target": "杯子", "snapshot_id": "snap_01", "reference": RIGHT}
    assert not commands.goals


@pytest.mark.parametrize("change", ["replace", "cancel", "map"])
def test_reference_lifetime(session, change):
    planner, _, commands = session
    record(planner.world_memory, 1, ("first", blue), ("second", red))
    planner.submit_owned_instruction("find cup", "ours", reference=RIGHT)
    assert planner._target_reference is not None
    if change == "replace":
        planner.submit_owned_instruction("find chair", "another")
    elif change == "cancel":
        planner.cancel_owned_instruction("ours")
    else:
        planner.navigation_state._deliver(NavigationState(
            boot_id="b1", map_id="map-a", map_content_epoch=2, sequence=2,
        ))
    assert planner._target_reference is None and not commands.goals


@pytest.mark.parametrize("bad", [{"snapshot_id": "snap_01", "site": "missing"}, {"snapshot_id": "snap_02", "site": "first"}])
def test_missing_reference(session, bad):
    planner, _, commands = session
    record(planner.world_memory, 1, ("first", blue), ("second", red))
    result = planner.submit_owned_instruction("find cup", "ours", reference=bad)
    assert not result["owned"] and result["state"] == "MEMORY_REFERENCE_UNAVAILABLE"
    assert not planner.world_memory.recall_attempts() and not commands.goals


@pytest.mark.asyncio
async def test_reference_to_verification(session, replay_now):
    planner, agent, commands = session
    goals, requests = queue.Queue(), queue.Queue()
    planner.nav_command.subscribe(lambda raw: goals.put(json.loads(raw)))
    planner.llm_request.subscribe(requests.put)
    t = replay_now - 0.55
    record(planner.world_memory, 1, ("first", blue), ("second", red), ts=t)
    wanted = agent._tool_query_memory("cup", **RIGHT, detail=True)["image_data_url"]
    other = agent._tool_query_memory("cup", snapshot_id="snap_01", site="first", detail=True)["image_data_url"]
    assert wanted != other
    planner.observation._deliver(_obs_msg(t + 0.05, 2, rx=1.0))
    # The selected region is in the first photo, but the suggested vantage point is the second.
    run = agent._new_run("再帮我找找刚才那只")
    task = asyncio.create_task(agent._tool_find_object("cup", run=run, snapshot_id="snap_02", reference=RIGHT))

    def reached(goal, seq, stamp):
        planner.navigation_goal_status._deliver(NavigationGoalStatus(
            ts=stamp, frame_id="map", boot_id="b1", sequence=seq, goal_epoch=seq,
            task_id=goal["task_id"], request_id=goal["request_id"], state=NavigationGoalState.REACHED,
        ))

    await asyncio.sleep(0)
    planner.observation._deliver(_obs_msg(t + 0.1, 3, rx=5.0))
    view = goals.get(timeout=2)
    assert view["x"] == 1 and planner._active_goal.purpose == "search"
    reached(view, 1, t + 0.15)
    planner.observation._deliver(_obs_msg(t + 0.2, 4, rx=1))
    prompt = requests.get(timeout=2)
    assert prompt.caller == "SemanticPlannerModule.visual_search"
    images = [p["image_url"]["url"] for p in prompt.messages[1]["content"] if p["type"] == "image_url"]
    assert wanted in images[:-1] and other not in images
    assert not run.object_confirmed
    planner.llm_response._deliver(LLMResponse(
        request_id=prompt.request_id, model="controlled-vision",
        text=json.dumps({"target_visible": True, "object_point": [500, 500],
                         "confidence": "high", "reason": "cup with a mark"}),
    ))
    approach = goals.get(timeout=2)
    reached(approach, 2, t + 0.25)
    planner._fast_vision = SimpleNamespace(verify_crop=lambda *_: pytest.fail("category-only comparison"))
    # The selected cup has moved to the left of its neighbor in the live view.
    for seq in (5, 6, 7):
        obs = _obs_msg(t + 0.05 * (seq + 1), seq, rx=2.3)
        obs.image.data[94:145, 141:179] = red
        obs.image.data[94:145, 193:231] = blue
        detections = tuple(
            Detection3D(id=name, label="cup", confidence=0.91, position=Vector3(3, y, 0.87),
                        bbox_2d=[left, 94, left + 38, 145], ts=obs.source_ts)
            for name, y, left in [("neighbor", -0.14, 193), ("selected", 0.0, 141)]
        )
        planner.observation._deliver(replace(
            obs, status="positive", detections=detections, scene_graph=replace(obs.scene_graph, objects=list(detections)),
        ))
        prompt = requests.get(timeout=2)
        assert prompt.caller == "SemanticPlannerModule.target_verification"
        images = [p["image_url"]["url"] for p in prompt.messages[1]["content"] if p["type"] == "image_url"]
        assert len(images) == 3 and images[-1] == wanted
        assert planner._verification.sample.bbox == (141, 94, 179, 145)
        answer = {"target_id": planner._verification.target.object_id, "verdict": "match", "reason": "a cup"}
        if seq != 5:
            answer.update(identity="distinctive_match", reason="matching chip on the rim")
        planner.llm_response._deliver(LLMResponse(
            request_id=prompt.request_id, model="controlled-vision", text=json.dumps(answer),
        ))
        assert planner._verification.confirmations == seq - 5
    result = json.loads(await asyncio.wait_for(task, 2))
    assert result["success"] and result["confirmed_target"]["reference"] == RIGHT
    live = result["last_observation"]
    observed = planner.world_memory.get_snapshot(live["snapshot_id"])
    assert observed.sequence == 7 and live["verdict"] == "match"
    assert next(obj.box for obj in observed.regions if obj.site == live["site"]) == (141, 94, 179, 145)
    assert live["snapshot_id"] not in {"snap_01", "snap_02"}
    attempt, = planner.world_memory.recall_attempts(run_id=run.run_id)
    assert attempt["reference"] == RIGHT and attempt["snapshot_id"] == "snap_02"
    assert [e["verdict"] for e in attempt["events"] if e["state"] == "reviewed"] == ["uncertain", "match", "match"]
    assert len(commands.goals) == 2


def test_scoped_rejection(session):
    planner, agent, _ = session
    memory = planner.world_memory
    record(memory, 1, ("first", red), ("second", red))
    original = memory.object_reference({"snapshot_id": "snap_01", "site": "first"})
    attempt = memory.start_attempt("visit", "find cup", "cup", reference=original)
    memory.record_action(attempt, "reviewed", verdict="mismatch", **RIGHT)
    plan = agent.plan_search("cup", **RIGHT)
    assert plan["decision"]["action"] == "verify_on_site"
    assert plan["decision"]["arguments"]["reference"] == RIGHT


def test_category_only_model(session):
    planner, _, commands = session
    record(planner.world_memory, 1, ("first", red), ("second", red))
    planner._backends.llm_module.client.is_fast_vision_local = True
    result = planner.submit_owned_instruction("find cup", "specific", reference=RIGHT)
    assert not result["owned"] and result["state"] == "REFERENCE_VISION_UNAVAILABLE"
    assert not commands.goals


def test_ambiguous_live_boxes():
    from decision.semantic_navigation.visual_grounding import project_target_to_bbox

    obs = _obs_msg(time.time(), 1)
    center = (2, 0, 0.87)
    boxes = [(100, 80, 175, 160), (147, 80, 224, 160)]
    assert project_target_to_bbox(center, obs.map_from_camera, obs.camera_info, detections=boxes) is None
    assert project_target_to_bbox(center, obs.map_from_camera, obs.camera_info, detections=boxes[:1]) == boxes[0]
    assert project_target_to_bbox(center, obs.map_from_camera, obs.camera_info, detections=[(13, 14, 18, 19)]) is None
