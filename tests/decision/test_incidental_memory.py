"""Recall what the robot passed before anyone named the object."""

import asyncio
import base64
import json
import queue
import threading
import time
from dataclasses import replace
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from decision.modules.agent_planner import AgentPlannerModule
from decision.modules.llm import LLMResponse
from decision.modules.semantic_planner import SemanticPlannerModule
from decision.tasks.agent import AgentLoop
from nav.services.goals import GoalService
from runtime.msgs.geometry import Vector3
from runtime.msgs.nav import NavigationGoalState, NavigationGoalStatus, NavigationState
from runtime.msgs.semantic import Detection3D
from tests.decision.test_agent_world_harness import _HarnessCommands, _obs_msg


@pytest.fixture
def session(tmp_path):
    commands = _HarnessCommands()
    goals = GoalService(command_module="nav.commands", product_session_id="test-session")
    goals.on_system_modules({"nav.commands": commands})
    goals.setup()
    planner = SemanticPlannerModule(
        map_query=SimpleNamespace(), product_session_id="test-session",
        approach_distance=0.72, visual_search=True, llm_backend="mock", verification_min_interval_s=0,
    )
    planner.on_system_modules({
        "nav.commands": commands, "nav.goals": goals,
        "LLMModule": SimpleNamespace(client=SimpleNamespace(supports_vision=True)),
    })
    planner.setup()
    planner.nav_command.subscribe(goals.goal_command._deliver)
    goals.goal_status.subscribe(planner.goal_status._deliver)
    goals.task_status.subscribe(planner.navigation_goal_status._deliver)
    agent = AgentPlannerModule(llm_backend="mock", conversation_db_path=str(tmp_path / "chat.db"))
    agent.on_system_modules({"SemanticPlannerModule": planner})
    state = NavigationState(boot_id="b1", map_id="map-a", map_content_epoch=1, sequence=1)
    goals.navigation_state._deliver(state)
    planner.navigation_state._deliver(state)
    agent._on_navigation_state(state)
    try:
        yield planner, agent, commands
    finally:
        agent.stop()
        planner.stop()
        goals.stop()


def sighting(ts, sequence, label="laptop", **kwargs):
    obs = _obs_msg(ts, sequence, **kwargs)
    obj = Detection3D(id="seen", label=label, confidence=0.91, position=Vector3(2, 0, 0.87),
                      bbox_2d=[80, 70, 200, 180], ts=ts)
    return replace(obs, status="positive", detections=(obj,), scene_graph=replace(obs.scene_graph, objects=[obj]))


def test_passive_capture(session):
    planner, _, commands = session
    t = time.time() - 0.3
    first = _obs_msg(t, 1)
    planner.observation._deliver(first)
    second = sighting(t + 0.1, 2)
    planner.observation._deliver(second)
    planner.observation._deliver(sighting(t + 0.15, 3))
    # The tracker still remembers a laptop outside the new view.
    last = _obs_msg(t + 0.2, 4, rx=5)
    planner.observation._deliver(replace(last, scene_graph=replace(last.scene_graph, objects=second.detections)))
    views = planner.world_memory.snapshots
    assert [v.labels for v in views] == [(), ("laptop",), ("laptop",), ()]
    assert views[1].ts == second.source_ts and views[1].sequence == 2
    assert views[2].ts == t + 0.15 and views[2].sequence == 3
    trace = planner.world_memory.recall("笔记本电脑", timeline=True)
    assert [v["sequence"] for v in trace["views"]] == [2, 3]
    assert trace["evidence"][0]["last_seen_ts"] == views[2].ts
    assert views[1].objects[0].position == (2, 0, 0.87)
    assert len(planner.world_memory.query_landmarks("笔记本电脑")) == 1
    assert not commands.goals


def test_late_landmarks(session):
    planner, _, commands = session
    t = time.time() - 0.2
    first = _obs_msg(t, 1)
    planner.observation._deliver(first)
    planner.observation._deliver(_obs_msg(t + 0.1, 2, rx=2))
    planner.record_view_snapshot(first, landmarks=[{"label": "desk", "point_norm": [500, 500]}])
    assert [(v.sequence, v.labels) for v in planner.world_memory.snapshots] == [(1, ("desk",)), (2, ())]
    assert not commands.goals


def test_same_time_views(session):
    planner, _, _ = session
    # Direct simulator captures can share a clock tick across different views.
    t = time.time()
    first = _obs_msg(t, 1)
    planner.record_view_snapshot(first)
    planner.record_view_snapshot(_obs_msg(t, 2, rx=1.2))
    planner.record_view_snapshot(first, landmarks=[{"label": "desk", "point_norm": [500, 500]}])
    assert [(v.sequence, v.labels) for v in planner.world_memory.snapshots] == [(1, ("desk",)), (2, ())]


def test_late_skipped_frame(session):
    planner, agent, commands = session
    t = time.time() - 0.3
    planner.observation._deliver(sighting(t, 1, label="cup"))
    # Sampling skips a similar view until FastVision recognises another object.
    middle = sighting(t + 0.1, 2, label="cup")
    middle.image.data[:] = 55
    planner.observation._deliver(middle)
    # The last sighting is retained on departure. Only the middle capture is skipped.
    planner.observation._deliver(sighting(t + 0.15, 3, label="cup"))
    planner.observation._deliver(_obs_msg(t + 0.2, 4, rx=2))
    memory = planner.world_memory
    assert [v.sequence for v in memory.snapshots] == [1, 3, 4]
    current_node = memory.current_node_id
    planner.record_view_snapshot(middle, landmarks=[{"label": "desk", "point_norm": [500, 500]}])
    assert [v.sequence for v in memory.snapshots] == [1, 2, 3, 4]
    assert memory.current_node_id == current_node
    assert memory.snapshots[1].bgr.mean() == 55
    assert memory.query_landmarks("cup")[0]["hits"] == 3
    assert [v["sequence"] for v in memory.recall("cup", timeline=True)["views"]] == [1, 3]
    result = agent._tool_query_memory("desk")["views"][0]
    assert result["sequence"] == 2 and set(result["labels"]) == {"desk", "cup"}
    assert not commands.goals


def test_capture_boundary(session):
    planner, _, commands = session
    t = time.time() - 0.3
    planner.observation._deliver(replace(_obs_msg(t, 1), status="unavailable"))
    planner.observation._deliver(_obs_msg(t + 0.1, 2, map_id="other"))
    assert not planner.world_memory.snapshots
    planner.observation._deliver(_obs_msg(t + 0.2, 3))
    old = planner.world_memory.snapshots[0].snapshot_id
    planner.navigation_state._deliver(NavigationState(
        boot_id="b1", sequence=2, map_id="map-b", map_content_epoch=1,
    ))
    planner.observation._deliver(_obs_msg(time.time(), 4, map_id="map-b"))
    assert planner.world_memory.get_snapshot(old) is None
    rejected = planner.submit_owned_instruction("find laptop", "expired", snapshot_id=old)
    assert not rejected["owned"] and rejected["state"] == "MEMORY_VIEW_UNAVAILABLE"
    assert not commands.goals


@pytest.mark.parametrize("map_id, epoch", [("", 0), ("map-a", 1)])
def test_first_map_binding(map_id, epoch):
    planner = SemanticPlannerModule(product_session_id="test-session", visual_search=True,
                                    allow_live_mapless=True, llm_backend="mock")
    planner.on_system_modules({})
    planner.setup()
    try:
        planner.observation._deliver(sighting(time.time(), 1, map_id=map_id, content_epoch=epoch))
        assert planner.world_memory.snapshots
        planner.navigation_state._deliver(NavigationState(
            boot_id="b1", sequence=1, map_id="map-a", map_content_epoch=1,
        ))
        assert bool(planner.world_memory.snapshots) == bool(map_id)
        assert bool(planner.world_memory.nodes) == bool(map_id)
    finally:
        planner.stop()


def test_recall_without_labels(session):
    planner, agent, commands = session
    t = time.time() - 0.3
    for n in range(8):
        obs = _obs_msg(t + n * 0.03, n + 1, rx=float(n))
        obs.image.data[:] = 30 + n * 15
        planner.observation._deliver(obs)
    page = agent._tool_query_memory("笔记本电脑")
    assert page["source"] == "visual_history" and page["map_id"] == "map-a"
    assert not any(item["label_match"] for item in page["views"])
    assert page["image_data_url"].startswith("data:image/jpeg;base64,")
    sheet = cv2.imdecode(np.frombuffer(base64.b64decode(page["image_data_url"].split(",")[1]), np.uint8), 1)
    assert sheet.shape[:2] == (528, 960)
    rest = agent._tool_query_memory("笔记本电脑", after=page["next_after"])
    assert [v["sequence"] for v in page["views"] + rest["views"]] == list(range(8, 0, -1))
    first = agent._tool_query_memory("笔记本电脑", snapshot_id="snap_01")
    image = cv2.imdecode(np.frombuffer(base64.b64decode(first["image_data_url"].split(",")[1]), np.uint8), 1)
    assert abs(image.mean() - 30) < 2
    assert len(first["views"]) == 1 and not first["views"][0]["objects"]
    assert not commands.goals and agent._active_run is None


def test_recall_known_object(session):
    planner, agent, commands = session
    t = time.time() - 0.3
    planner.observation._deliver(sighting(t, 1))
    planner.observation._deliver(_obs_msg(t + 0.1, 2, rx=5))
    page = agent._tool_query_memory("笔记本电脑")
    best = page["views"][0]
    assert best["label_match"] and best["snapshot_id"] == "snap_01"
    assert best["observed_from"] == [0.0, 0.0, 0.87]
    assert best["objects"] == [{"label": "laptop", "object_position": [2, 0, 0.87]}]
    assert not commands.goals


def test_mcp_recall_image(session):
    from gateway.mcp_server import MCPServerModule, _text

    planner, _, commands = session
    planner.observation._deliver(_obs_msg(time.time(), 1))
    server = MCPServerModule()
    server.on_system_modules({"MCPServerModule": server, "SemanticPlannerModule": planner})
    tool = next(item for item in server._tool_list if item["name"] == "query_memory")
    output = _text(1, server.query_memory("laptop"), output_schema=tool["outputSchema"])["result"]
    assert output["content"][1]["type"] == "image"
    assert output["structuredContent"]["views"][0]["snapshot_id"] == "snap_01"
    assert "base64" not in output["content"][0]["text"] and not commands.goals


def test_index_image_links(session):
    from gateway.mcp_server import MCPServerModule
    from memory.modules.episodic import EpisodicMemoryModule

    planner, agent, commands = session
    obs = sighting(time.time() - 0.2, 1)
    planner.observation._deliver(obs)
    episodic = EpisodicMemoryModule()
    episodic.setup()
    episodic.observation._deliver(obs)
    hit = dict(x=0.0, y=0.0, z=0.87, ts=obs.source_ts, sequence=obs.sequence, labels="laptop",
               map_id="map-a", map_content_epoch=1, frame_id="map", navigable=True, score=0.9)
    vector = SimpleNamespace(query_location=lambda _: dict(
        found=True, best=hit, results=[hit], semantic_encoder_ready=True, navigable=True, degraded=False,
    ))
    agent._backends.vector_memory = vector
    server = MCPServerModule()
    server.on_system_modules({"SemanticPlannerModule": planner, "VectorMemoryModule": vector,
                              "EpisodicMemoryModule": episodic})
    history = agent._tool_query_memory("laptop")
    sid = history["views"][0]["snapshot_id"]
    assert history["vector_hint"]["snapshot_id"] == sid
    hits = json.loads(server.query_memory("laptop"))["results"]
    assert {item["source"] for item in hits} == {"episodic", "vector"}
    for item in hits:
        assert item["snapshot_id"] == sid and item["ts"] == history["views"][0]["ts"]
        assert item["observed_from"] == [0, 0, 0.87]
    # The same sequence number and timestamp cannot link across map revisions.
    hit["map_content_epoch"] = 2
    assert "snapshot_id" not in agent._tool_query_memory("laptop")["vector_hint"]
    assert not commands.goals


def test_agent_reads_images(session):
    planner, agent, commands = session
    planner.observation._deliver(_obs_msg(time.time(), 1))
    calls = iter([
        {"name": "query_memory", "arguments": '{"text":"laptop"}'},
        {"name": "done", "arguments": '{"summary":"reviewed","success":true}'},
    ])

    async def chat(messages, tools=None):
        return {"tool_calls": [{"id": "c", "type": "function", "function": next(calls)}]}

    loop = AgentLoop(
        llm_client=SimpleNamespace(supports_vision=True, chat_with_tools=chat),
        tool_registry={}, tool_list=[], tool_handlers={"query_memory": agent._tool_query_memory},
        context_fn=agent._agent_context, max_steps=3,
    )
    state = asyncio.run(loop.run("Have you seen a laptop?"))
    text = next(m["content"] for m in state.messages if m["role"] == "tool")
    assert "base64" not in text
    assert json.loads(text)["views"][0]["snapshot_id"] == "snap_01"
    assert any(part["type"] == "image_url" for m in state.messages if isinstance(m.get("content"), list)
               for part in m["content"])
    assert not commands.goals


def test_attempt_restart(session, tmp_path):
    from memory.modules.temporal import TemporalMemoryModule
    from tests.decision.test_scene_changes import reopen

    planner, _, commands = session
    writer = TemporalMemoryModule(save_dir=str(tmp_path))
    writer.setup()
    writer.start()
    memory = planner.world_memory
    memory.use_history(writer, "test-session")
    try:
        planner.submit_owned_instruction("find laptop", "errand")
        assert planner.cancel_owned_instruction("errand", "operator_changed_mind")
        attempt, = memory.recall_attempts(run_id="errand")
        assert attempt["instruction"] == "find laptop"
        assert attempt["session_id"] == "test-session"
        assert attempt["events"][-1]["state"] == "cancelled"
        assert attempt["events"][-1]["reason"] == "operator_changed_mind"
        assert not commands.goals
    finally:
        writer.stop()

    restored, writer = reopen(tmp_path, "tomorrow")
    try:
        assert restored.world_memory.recall_attempts("笔记本电脑") == [attempt]
        assert not restored.world_memory.recall_attempts("cup")
        assert restored._active_goal is None and not restored._current_instruction
        restored.world_memory.bind_context(("tomorrow", "map-a", 2))
        assert not restored.world_memory.recall_attempts(run_id="errand")
    finally:
        restored.stop()
        writer.stop()


def test_return_to_view(session):
    planner, agent, commands = session
    sent = threading.Event()
    planner.nav_command.subscribe(lambda _: sent.set())
    t = time.time() - 0.25
    planner.observation._deliver(_obs_msg(t, 1, rx=1.5))
    planner.observation._deliver(_obs_msg(t + 0.1, 2, rx=5.0))
    page = agent._tool_query_memory("笔记本电脑")
    old = page["views"][-1]
    assert old["observed_from"][0] == 1.5 and not old["label_match"]
    assert not commands.goals
    planner.submit_owned_instruction("find laptop", "return", snapshot_id=old["snapshot_id"])
    planner.observation._deliver(_obs_msg(time.time(), 3, rx=5.0))
    assert sent.wait(2)
    task = planner._active_goal
    assert task.purpose == "search" and task.pose.x == 1.5 and task.target is None
    planner.navigation_goal_status._deliver(NavigationGoalStatus(
        ts=time.time(), frame_id="map", boot_id="b1", sequence=1, goal_epoch=1,
        task_id=task.task_id, request_id=task.request_id, state=NavigationGoalState.REACHED,
    ))
    status = planner.owned_instruction_status("return")
    assert status["state"] == "SEARCHING" and not status["success"] and not status["terminal"]
    assert planner._search.after_ts > t and "confirmed_target" not in status


@pytest.mark.parametrize("cancel", [False, True], ids=["blocked", "cancelled"])
def test_revisit_preview(session, cancel):
    planner, _, commands = session
    workers = queue.Queue()
    release = threading.Event()
    preview = commands.preview_plan

    def blocked(x, y, z):
        workers.put(threading.current_thread())
        assert release.wait(2)
        return preview(x, y, z) if cancel else {"feasible": False}

    commands.preview_plan = blocked
    planner.observation._deliver(_obs_msg(time.time() - 0.1, 1))
    planner.submit_owned_instruction("find laptop", "return", snapshot_id="snap_01")
    planner.observation._deliver(_obs_msg(time.time(), 2, rx=5))
    worker = workers.get(timeout=2)
    search = planner._search
    if cancel:
        assert planner.cancel_owned_instruction("return")
    release.set()
    worker.join(timeout=2)
    assert not worker.is_alive() and not search.pending
    if not cancel:
        assert search.rejected == [(0.0, 0.0, 0.87, 0.0)]
    assert not commands.goals and not planner.owned_instruction_status("return")["success"]
    attempt, = planner.world_memory.recall_attempts(run_id="return")
    result = attempt["events"][-1]
    assert result["state"] == ("cancelled" if cancel else "preview_rejected")
    if not cancel:
        assert result["snapshot_id"] == "snap_01"
        assert result["reason"] == "no_reachable_view"


@pytest.mark.parametrize("miss", ["", "ts", "sequence", "map_id"], ids=["hit", "time", "sequence", "map"])
def test_vector_view_binding(session, miss):
    planner, _, commands = session
    t = time.time() - 0.2
    planner.observation._deliver(sighting(t, 1, label="desk", rx=1.5))
    planner.observation._deliver(_obs_msg(t + 0.1, 2, rx=5))
    # Use different coordinates to expose any direct dispatch of the vector hit.
    best = dict(x=20.0, y=12.0, z=1.0, frame_id="map", score=0.9, navigable=True,
                map_id="map-a", map_content_epoch=1, ts=t, sequence=1)
    if miss:
        best[miss] = {"ts": t + 0.1, "sequence": 2, "map_id": "map-b"}[miss]
    stats = {"semantic_encoder_ready": True, "degraded": False}
    planner._backends.vector_memory = SimpleNamespace(
        query_location=lambda _: json.dumps(dict(found=True, navigable=True, best=best, **stats)),
        get_memory_stats=lambda: json.dumps(stats),
    )
    if miss:
        assert not planner._try_vector_memory("find laptop")
        assert planner._memory_view is None and not commands.goals
        return
    sent = threading.Event()
    planner.nav_command.subscribe(lambda _: sent.set())
    planner.submit_owned_instruction("find laptop", "vector")
    planner.observation._deliver(_obs_msg(time.time(), 3, rx=5))
    assert sent.wait(2)
    goal = planner._active_goal
    assert goal.purpose == "search" and goal.target is None
    assert goal.pose.x == 1.5


def test_known_object_approach(session):
    planner, _, commands = session
    sent = threading.Event()
    planner.nav_command.subscribe(lambda _: sent.set())
    t = time.time() - 0.25
    planner.observation._deliver(sighting(t, 1))
    planner.observation._deliver(_obs_msg(t + 0.1, 2, rx=5))
    assert not commands.goals
    planner.submit_owned_instruction("帮我找笔记本电脑", "return")
    assert sent.wait(2)
    task = planner._active_goal
    assert task.purpose == "object" and task.target.position == (2.0, 0.0, 0.87)
    assert task.pose.x != 2.0 and task.pose.x != 0.0
    assert not planner.owned_instruction_status("return")["success"]


def test_live_match_precedes_history(session):
    planner, _, _ = session
    sent = threading.Event()
    planner.nav_command.subscribe(lambda _: sent.set())
    t = time.time() - 0.25
    planner.observation._deliver(sighting(t, 1))
    planner.observation._deliver(sighting(t + 0.05, 2))
    current = sighting(t + 0.1, 3, rx=5.0)
    current.detections[0].position = Vector3(7, 0, 0.87)
    planner.observation._deliver(current)
    planner.submit_owned_instruction("find laptop", "current")
    assert sent.wait(2)
    assert planner._active_goal.target.position == (7, 0, 0.87)


@pytest.mark.parametrize("labelled", [True, False])
@pytest.mark.asyncio
async def test_recall_to_confirmation(session, labelled):
    planner, agent, commands = session
    events = queue.Queue()
    requests = queue.Queue()
    planner.nav_command.subscribe(lambda raw: events.put(json.loads(raw)))
    planner.llm_request.subscribe(requests.put)
    t = time.time() - 0.4
    planner.observation._deliver(_obs_msg(t, 1))
    planner.observation._deliver(_obs_msg(t + 0.05, 2, rx=5))
    page = agent._tool_query_memory("laptop")
    hint = page["views"][-1]["snapshot_id"]
    assert not commands.goals and not page["views"][-1]["label_match"]

    def reached(goal, seq, stamp):
        planner.navigation_goal_status._deliver(NavigationGoalStatus(
            ts=stamp, frame_id="map", boot_id="b1", sequence=seq, goal_epoch=seq,
            task_id=goal["task_id"], request_id=goal["request_id"], state=NavigationGoalState.REACHED,
        ))

    run = agent._new_run("find laptop")
    task = asyncio.create_task(agent._tool_find_object("laptop", snapshot_id=hint, run=run))
    await asyncio.sleep(0)
    planner.observation._deliver(_obs_msg(t + 0.1, 3, rx=5))
    view = events.get(timeout=2)
    assert view["x"] == 0 and planner._active_goal.purpose == "search"
    reached(view, 1, t + 0.15)
    assert requests.empty() and not run.object_confirmed
    if labelled:
        planner.observation._deliver(sighting(t + 0.2, 4))
    else:
        # The passive detector has no laptop class. Inspect the new view first.
        planner.observation._deliver(_obs_msg(t + 0.2, 4))
        request = requests.get(timeout=2)
        assert request.caller == "SemanticPlannerModule.visual_search"
        assert planner._visual_search_pending["obs"].sequence == 4
        planner.llm_response._deliver(LLMResponse(
            request_id=request.request_id, model="controlled-vision",
            text=json.dumps({"target_visible": True, "object_point": [500, 500],
                             "confidence": "high", "reason": "open laptop"}),
        ))
    approach = events.get(timeout=2)
    assert planner._active_goal.purpose == "object"
    reached(approach, 2, t + 0.25)
    assert requests.empty() and not run.object_confirmed
    for seq in (5, 6):
        obs = (sighting if labelled else _obs_msg)(t + 0.05 * (seq + 1), seq, rx=1.3)
        planner.observation._deliver(obs)
        request = requests.get(timeout=2)
        assert request.caller == "SemanticPlannerModule.target_verification"
        assert not planner.owned_instruction_status(run.run_id)["success"]
        planner.llm_response._deliver(LLMResponse(
            request_id=request.request_id, model="controlled-vision",
            text=json.dumps({"target_id": planner._verification.target.object_id,
                             "verdict": "match", "reason": "controlled evidence"}),
        ))
    result = json.loads(await asyncio.wait_for(task, 2))
    assert result["success"] and result["confirmations"] == 2
    assert result["confirmed_target"]["timestamp"] == obs.source_ts
    assert run.object_confirmed and len(commands.goals) == 2
    last = agent._tool_query_memory("laptop")["views"][0]
    assert last["label_match"] and last["sequence"] == obs.sequence
    assert last["verification"]["confirmed"] and last["verification"]["task_id"] == approach["task_id"]
    attempt, = planner.world_memory.recall_attempts(run_id=run.run_id)
    assert attempt["snapshot_id"] == hint
    actions = attempt["events"]
    legs = [step for step in actions if step["state"] == "dispatched"]
    assert [step["purpose"] for step in legs] == ["search", "object"]
    assert [step["task_id"] for step in legs] == [view["task_id"], approach["task_id"]]
    assert [step["request_id"] for step in legs] == [view["request_id"], approach["request_id"]]
    assert [step["task_id"] for step in actions if step["state"] == "reached"] == [
        view["task_id"], approach["task_id"],
    ]
    evidence = [step for step in actions if step["state"] == "reviewed"]
    assert [step["verdict"] for step in evidence] == ["match", "match"]
    assert [planner.world_memory.get_snapshot(step["snapshot_id"]).sequence for step in evidence] == [5, 6]
    assert actions[-1]["state"] == "confirmed" and actions[-1]["task_id"] == approach["task_id"]
    assert len(commands.goals) == 2


def test_search_interrupted(session, tmp_path):
    from memory.modules.temporal import TemporalMemoryModule
    from tests.decision.test_scene_changes import reopen

    planner, _, commands = session
    writer = TemporalMemoryModule(save_dir=str(tmp_path))
    writer.setup()
    writer.start()
    memory = planner.world_memory
    memory.use_history(writer, "test-session")
    try:
        planner.submit_owned_instruction("find cup", "one")
        planner.submit_owned_instruction("find laptop", "two")
        planner.navigation_state._deliver(NavigationState(
            boot_id="b1", map_id="map-b", map_content_epoch=1, sequence=2,
        ))
        assert not memory.recall_attempts()
        assert not commands.goals
    finally:
        writer.stop()

    restored, writer = reopen(tmp_path, "tomorrow")
    try:
        second, first = restored.world_memory.recall_attempts()
        assert first["run_id"] == "one" and second["run_id"] == "two"
        assert [e["state"] for e in first["events"]] == ["requested", "superseded"]
        assert [e["state"] for e in second["events"]] == ["requested", "interrupted"]
        assert second["events"][-1]["reason"] == "semantic_navigation_context_changed"
        assert not restored._active_goal
    finally:
        restored.stop()
        writer.stop()


def test_shutdown_before_sighting(session):
    planner, _, commands = session
    planner.submit_owned_instruction("find cup", "one")
    assert planner.cancel_owned_instruction("one")
    planner.submit_owned_instruction("find laptop", "two")
    planner.stop()
    second, first = planner.world_memory.recall_attempts()
    assert [e["state"] for e in first["events"]] == ["requested", "cancelled"]
    assert [e["state"] for e in second["events"]] == ["requested", "interrupted"]
    assert second["events"][-1]["reason"] == "semantic_planner_stopped"
    assert not commands.goals
