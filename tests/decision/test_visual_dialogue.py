"""Pointing, corrections, and asking for a visit in the conversation entry point."""

import json
import time
from datetime import datetime, timedelta

import pytest

from decision.tasks.robot_memory import robot_owner
from decision.tasks.sdk_agent import TurnResult
from tests.decision.test_agent_conversations import agent as agent
from tests.decision.test_agent_conversations import submit, wait_approval, wait_turn
from tests.decision.test_region_recall import blue, record, red
from tests.decision.test_scene_changes import planner as planner


@pytest.fixture
def chat(agent, planner, monkeypatch):
    agent.on_system_modules({"SemanticPlannerModule": planner})

    async def runner(**kwargs):
        return TurnResult("reply", "free conversation", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    cid = agent.create_conversation()["conversation_id"]
    return agent, cid, planner.world_memory


def last_reply(agent, cid):
    return next(m for m in reversed(agent.get_conversation(cid)["messages"]) if m["role"] == "assistant")


def test_point_and_correct(chat):
    agent, cid, memory = chat
    now = time.time()
    record(memory, 1, ("a", red), ("b", red), ts=now - 1)
    turn = submit(agent, cid, "start", "刚才桌上那只杯子呢？")
    assert turn["kind"] == "clarification" and "左边" in turn["text"] and "右边" in turn["text"]
    question = last_reply(agent, cid)
    assert question["metadata"]["choices"] == ["左边那只", "右边那只"]
    record(memory, 2, ("b", red), ("a", red), ts=now)
    for i, (phrase, wanted) in enumerate([
        ("右边那只", "b"), ("不是那个，是刚才左边那只。", "a"), ("另外一个", "b"), ("对，就是它。", "b"),
    ]):
        turn = submit(agent, cid, str(i), phrase, reply_to_message_id=question["id"] if not i else None)
        assert turn["kind"] == "reply" and "snap_" not in turn["text"]
        focus = last_reply(agent, cid)["metadata"]["visual_focus"]
        assert (focus["snapshot_id"], focus["site"]) == ("snap_01", wanted)
    assert agent._active_run is None and not agent.get_conversation(cid)["approvals"]
    assert not agent._conversation_store().read_robot_memory(owner_id=robot_owner())["memories"]


def test_photo_scope(chat):
    agent, cid, memory = chat
    record(memory, 1, ("left", blue), ("right", red), ts=time.time())
    answer = submit(agent, cid, "which", "刚才那只红杯子呢？")
    assert answer["kind"] == "reply"
    assert last_reply(agent, cid)["metadata"]["visual_focus"]["site"] == "right"
    other = agent.create_conversation()["conversation_id"]
    assert submit(agent, other, "also", "另外一只")["kind"] == "clarification"
    assert not last_reply(agent, other)["metadata"].get("visual_focus")
    memory.bind_context(("b1", "map-a", 2))
    record(memory, 1, ("left", red), ("right", blue), ts=time.time())
    stale = submit(agent, cid, "visit", "对，就是它，过去再看看。")
    assert stale["kind"] == "clarification" and not agent.get_conversation(cid)["approvals"]
    assert agent._active_run is None


def test_yesterday_question(chat):
    agent, cid, memory = chat
    today = datetime.now().replace(hour=0, minute=0, second=0, microsecond=0)
    record(memory, 1, ("old", blue), ts=(today - timedelta(hours=2)).timestamp())
    record(memory, 2, ("new", red), ts=today.timestamp())
    reply = submit(agent, cid, "history", "我昨天看到的那个杯子，现在还在那里吗？")
    assert reply["kind"] == "reply" and "现在" in reply["text"]
    assert "还在原地" not in reply["text"]
    assert last_reply(agent, cid)["metadata"]["visual_focus"]["snapshot_id"] == "snap_01"
    assert agent._active_run is None and not agent.get_conversation(cid)["approvals"]


@pytest.mark.parametrize("mode,approve", [("default", True), ("default", False), ("read_only", False)])
def test_visit_approval(chat, mode, approve, monkeypatch):
    agent, cid, memory = chat
    record(memory, 1, ("left", blue), ("right", red), ts=time.time())
    submit(agent, cid, "which", "刚才那只杯子呢？")
    submit(agent, cid, "choose", "右边那只")
    calls = []

    async def visit(*, run, **kwargs):
        calls.append(kwargs)
        run.motion_attempted = run.motion_success = run.object_confirmed = True
        fresh = record(memory, 2, ("found", red), ("neighbor", blue), ts=time.time())
        return json.dumps({
            "success": True, "confirmed_target": {"reference": kwargs["reference"]}, "confirmations": 2,
            "last_observation": {"snapshot_id": fresh.snapshot_id, "site": "found", "verdict": "match"},
        })

    monkeypatch.setattr(agent, "_tool_find_object", visit)
    receipt = agent.submit_conversation_message(
        cid, "again", "对，就是它，过去再看看。", permission_mode=mode, motion_guard=lambda admit, call_id: admit(),
    )
    if mode == "default":
        approval = wait_approval(agent, cid)
        assert approval["tool_name"] == "find_object"
        assert approval["arguments"]["reference"] == {"snapshot_id": "snap_01", "site": "right"}
        assert not calls and agent._active_run is None
        agent.decide_conversation_approval(cid, approval["approval_id"], approve)
    done = wait_turn(agent, cid, receipt["turn_id"])
    assert len(calls) == int(approve)
    if approve:
        assert calls == [approval["arguments"]] and done["kind"] == "task_complete"
        photo = next(m for m in reversed(agent.get_conversation(cid)["messages"]) if m["kind"] == "query_memory")
        assert json.loads(photo["text"])["detail"]["site"] == "found"
        assert last_reply(agent, cid)["metadata"]["visual_focus"]["site"] == "right"
    else:
        assert done["state"] == "failed" and agent._active_run is None
        reason = "permission_read_only" if mode == "read_only" else "approval_denied"
        assert done["failure_reason"] == reason and reason not in done["text"]
        assert ("只读" if mode == "read_only" else "没有出发") in done["text"]


def test_reference_not_permission(chat):
    agent, cid, memory = chat
    record(memory, 1, ("one", red), ts=time.time())
    def no_motion(*args):
        pytest.fail("no permission to move was requested")

    for i, text in enumerate([
        "刚才那只杯子呢？", "对，就是它。", "它还在那里吗？", "过去再看看？", "不要过去看。", "如果我让你去找它呢？",
    ]):
        reply = submit(agent, cid, f"q-{i}", text, permission_mode="full_access", motion_guard=no_motion)
        assert reply["state"] == "completed"
    assert agent._active_run is None and not agent.get_conversation(cid)["approvals"]


def test_quoted_picture(chat, monkeypatch):
    agent, cid, memory = chat
    view = record(memory, 1, ("first", red), ("second", red), ts=time.time())
    submit(agent, cid, "ask", "刚才那只杯子呢？")
    photo = next(m for m in agent.get_conversation(cid)["messages"] if m["kind"] == "query_memory")
    record(memory, 2, ("second", red), ("first", red), ts=time.time())
    quote = f"照片右边的红色杯子\nsnapshot_id=snap_01，site=second，ts={view.ts}"
    submit(agent, cid, "pick", "我说的是这只。", reply_to_message_id=photo["id"], reply_quote=quote)
    focus = last_reply(agent, cid)["metadata"]["visual_focus"]
    assert focus["site"] == "second" and focus["snapshot_id"] == "snap_01"
    # A less formulaic request still goes through the SDK and retains the selected image.
    seen = []

    async def runner(invoke_tool, **kwargs):
        seen.append(await invoke_tool("find_object", {"target": "cup"}, "follow-up"))
        return TurnResult("reply", "没有执行。", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    receipt = agent.submit_conversation_message(cid, "free", "方便的话请你绕过去看看它还在不在")
    approval = wait_approval(agent, cid)
    assert approval["arguments"]["reference"] == {"snapshot_id": "snap_01", "site": "second"}
    agent.decide_conversation_approval(cid, approval["approval_id"], False)
    assert wait_turn(agent, cid, receipt["turn_id"])["state"] == "failed"
    assert json.loads(seen[0])["reason"] == "approval_denied"


def test_sdk_photo_turn(chat, monkeypatch):
    agent, cid, memory = chat
    record(memory, 1, ("a", red), ("b", blue), ts=time.time())

    async def runner(invoke_tool, **kwargs):
        await invoke_tool("query_memory", {"text": "杯子", "snapshot_id": "snap_01"}, "photo")
        return TurnResult("clarification", "蓝的还是红的？", [], choices=["蓝色那只", "红色那只"])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    submit(agent, cid, "open", "找出离开房间以前的那张图。")
    submit(agent, cid, "pick", "蓝色那只")
    assert last_reply(agent, cid)["metadata"]["visual_focus"]["site"] == "b"


def test_spoken_recheck(chat):
    agent, cid, memory = chat
    record(memory, 1, ("a", red), ("b", blue), ts=time.time())
    submit(agent, cid, "ask", "刚才那只杯子呢？")
    submit(agent, cid, "pick", "右边那只")
    result = submit(agent, cid, "find", "刚才桌上那只，帮我再找找。", permission_mode="read_only")
    assert result["failure_reason"] == "permission_read_only"
    assert not agent._active_run


def test_unclear_order(chat):
    agent, cid, memory = chat
    photo = record(memory, 1, ("first", red), ("second", red), ts=time.time())
    photo.regions[0].box = photo.regions[1].box
    answer = submit(agent, cid, "ask", "刚才那只杯子呢？")
    assert answer["kind"] == "clarification" and "点一下" in answer["text"]
    again = submit(agent, cid, "try", "左边那只，帮我再找找。")
    assert again["kind"] == "clarification" and not agent.get_conversation(cid)["approvals"]


def test_reject_without_replacement(chat):
    agent, cid, memory = chat
    record(memory, 1, ("a", red), ("b", red), ts=time.time())
    submit(agent, cid, "show", "刚才那只杯子呢？")
    submit(agent, cid, "pick", "右边那只")
    reply = submit(agent, cid, "mistake", "不是它，帮我再找找。", permission_mode="read_only")
    assert reply["kind"] == "clarification"
    assert not agent.get_conversation(cid)["approvals"] and not agent._active_run


def test_other_target(chat, monkeypatch):
    agent, cid, memory = chat
    record(memory, 1, ("one", red), ts=time.time())
    submit(agent, cid, "show", "刚才那只杯子呢？")

    async def runner(invoke_tool, **kwargs):
        await invoke_tool("find_object", {"target": "laptop"}, "neighbor")
        return TurnResult("reply", "没有执行。", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    receipt = agent.submit_conversation_message(cid, "different", "帮我去找它旁边的笔记本电脑")
    approval = wait_approval(agent, cid)
    assert approval["arguments"] == {"target": "laptop"}
    agent.decide_conversation_approval(cid, approval["approval_id"], False)
    assert wait_turn(agent, cid, receipt["turn_id"])["state"] == "failed"


def test_change_color(chat):
    agent, cid, memory = chat
    record(memory, 1, ("a", red), ("b", blue), ts=time.time())
    submit(agent, cid, "red", "刚才那只红杯子呢？")
    response = submit(agent, cid, "switch", "不是它，是蓝色那只。")
    assert response["kind"] == "reply" and "蓝色" in response["text"]
    assert last_reply(agent, cid)["metadata"]["visual_focus"]["site"] == "b"


def test_decline_and_repair(chat):
    agent, cid, memory = chat
    record(memory, 1, ("left", blue), ("right", red), ts=time.time())
    submit(agent, cid, "pick", "刚才那只红杯子呢？")
    answer = submit(agent, cid, "wrong", "不是它。")
    assert answer["kind"] == "clarification"
    assert not last_reply(agent, cid)["metadata"]["visual_focus"]["site"]
    retry = submit(agent, cid, "retry", "再去看看。", permission_mode="read_only")
    assert retry["kind"] == "clarification"
    submit(agent, cid, "correct", "左边那只")
    assert last_reply(agent, cid)["metadata"]["visual_focus"]["site"] == "left"
    assert agent._active_run is None and not agent.get_conversation(cid)["approvals"]


@pytest.mark.parametrize("correction", ["不是那个，是左边那只。", "另一只", "另外一只"])
def test_change_by_position(chat, correction):
    agent, cid, memory = chat
    record(memory, 1, ("left", blue), ("right", red), ts=time.time())
    submit(agent, cid, "pick", "刚才那只红杯子呢？")
    answer = submit(agent, cid, "other", correction)
    assert answer["kind"] == "reply" and "蓝色" in answer["text"] and "红" not in answer["text"]
    assert last_reply(agent, cid)["metadata"]["visual_focus"]["site"] == "left"


def test_named_revisit(chat):
    agent, cid, memory = chat
    record(memory, 1, ("left", blue), ("right", red), ts=time.time())
    ask = submit(agent, cid, "ask", "刚才那只红杯子，帮我再去看看？", permission_mode="read_only")
    assert ask["state"] == "completed" and ask["kind"] != "task_complete"
    retry = submit(agent, cid, "visit", "刚才那只红杯子，帮我再去看看。", permission_mode="read_only")
    assert retry["failure_reason"] == "permission_read_only"
    assert not agent._active_run


def test_localized_selection(chat):
    agent, cid, memory = chat
    view = record(memory, 1, ("first", red), ("second", blue), ts=time.time())
    submit(agent, cid, "start", "刚才那只杯子呢？")
    source = next(m for m in agent.get_conversation(cid)["messages"] if m["kind"] == "query_memory")
    quote = f"照片右边的蓝色杯子\nsnapshot_id=snap_01，site=second，ts={view.ts}"
    chosen = submit(agent, cid, "select", "我说的是这只。", reply_to_message_id=source["id"], reply_quote=quote)
    assert "蓝色杯子" in chosen["text"] and "cup" not in chosen["text"]
    assert last_reply(agent, cid)["metadata"]["visual_focus"]["target"] == "cup"


@pytest.mark.parametrize("twins", [False, True])
def test_rejected_followup(chat, twins):
    agent, cid, memory = chat
    cups = [("red", red), ("blue", blue)] if twins else [("red", red)]
    record(memory, 1, *cups, ts=time.time())
    submit(agent, cid, "pick", "刚才那只红杯子呢？")
    submit(agent, cid, "decline", "不是它")
    no_choice = submit(agent, cid, "retry", "再去看看。", permission_mode="read_only")
    assert no_choice["kind"] == "clarification" and agent._active_run is None
    reply = submit(agent, cid, "other", "那另一只呢？")
    if twins:
        assert reply["kind"] == "reply" and "蓝色" in reply["text"]
        assert last_reply(agent, cid)["metadata"]["visual_focus"]["site"] == "blue"
    else:
        assert reply["kind"] == "clarification"
    assert not agent.get_conversation(cid)["approvals"]
