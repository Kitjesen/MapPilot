"""Focused tests for event-driven approvals, bot profiles, turn cancellation, SSE events, and runtime extraction."""

from __future__ import annotations

import asyncio
import threading
import time
from types import SimpleNamespace

import pytest

from decision.llm.client import LLMConfig
from decision.modules.agent_planner import AgentPlannerModule
from decision.tasks.conversation import ConversationError, ConversationStore
from decision.tasks.conversation_runtime import _supports_kwarg, build_conversation_instructions
from decision.tasks.sdk_agent import TurnResult
from gateway.services.host.event_handlers import handle_agent_message


@pytest.fixture
def agent(tmp_path, monkeypatch):
    module = AgentPlannerModule(conversation_db_path=str(tmp_path / "conversations.db"), timeout=3)
    module._llm_client = SimpleNamespace(config=LLMConfig())
    monkeypatch.setattr(module, "conversation_available", lambda: True)
    yield module
    module.stop()


def _wait_turn(agent: AgentPlannerModule, cid: str, turn_id: str, *, states: set[str] | None = None) -> dict:
    future = agent._conversation_turn_futures.get(turn_id)
    if future is not None:
        future.result(timeout=3.0)
    done_states = states or {"completed", "failed", "cancelled", "interrupted"}
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        turn = agent.get_conversation_turn(cid, turn_id)
        if turn["state"] in done_states:
            return turn
        time.sleep(0.01)
    pytest.fail(f"turn {turn_id} did not reach {done_states}")


# ---------------------------------------------------------------------------
# 1. Event-driven approval wait
# ---------------------------------------------------------------------------


def test_wait_approval_wakes_immediately_on_decision(tmp_path):
    store = ConversationStore(tmp_path / "approval.db")
    try:
        cid = store.create()["conversation_id"]
        turn, _ = store.accept(cid, "m1", "go", None)
        approval = store.request_approval(cid, turn["turn_id"], "call-1", "navigate_to", {"x": 1, "y": 2})

        result: list[dict] = []
        started = threading.Event()

        def waiter():
            started.set()
            result.append(store.wait_approval(cid, approval["approval_id"], timeout=5.0))

        thread = threading.Thread(target=waiter)
        thread.start()
        assert started.wait(1.0)
        time.sleep(0.02)

        t0 = time.monotonic()
        store.decide_approval(cid, approval["approval_id"], True)
        thread.join(timeout=1.0)
        elapsed = time.monotonic() - t0

        assert not thread.is_alive()
        assert elapsed < 0.3
        assert result[0]["state"] == "approved"
        # Already-decided approval returns immediately without blocking.
        assert store.wait_approval(cid, approval["approval_id"], timeout=5.0)["state"] == "approved"
    finally:
        store.close()


def test_wait_approval_wakes_immediately_on_finish_cancel(tmp_path):
    store = ConversationStore(tmp_path / "approval-cancel.db")
    try:
        cid = store.create()["conversation_id"]
        turn, _ = store.accept(cid, "m1", "go", None)
        approval = store.request_approval(cid, turn["turn_id"], "call-1", "navigate_to", {"x": 1, "y": 2})

        result: list[dict] = []
        started = threading.Event()

        def waiter():
            started.set()
            result.append(store.wait_approval(cid, approval["approval_id"], timeout=5.0))

        thread = threading.Thread(target=waiter)
        thread.start()
        assert started.wait(1.0)
        time.sleep(0.02)

        t0 = time.monotonic()
        store.finish(cid, turn["turn_id"], state="cancelled", kind="control", text="cancelled", model_items=[])
        thread.join(timeout=1.0)
        elapsed = time.monotonic() - t0

        assert not thread.is_alive()
        assert elapsed < 0.3
        assert result[0]["state"] == "cancelled"
    finally:
        store.close()


# ---------------------------------------------------------------------------
# 2. Backend-persisted Bot Profiles & test_model_connection
# ---------------------------------------------------------------------------


def test_bot_profiles_seed_validate_persist_and_protect_default(tmp_path):
    db_path = tmp_path / "bots.db"
    store = ConversationStore(db_path)
    bots = store.list_bots()["bots"]
    assert [bot["id"] for bot in bots] == ["lingtu-default", "inspection", "navigation", "maintenance"]
    assert bots[0]["name"] == "LingTu" and bots[0]["shape"] == "orb" and bots[0]["color"] == "graphite"
    assert bots[1]["capabilities"] == ["巡检", "证据", "报告"]

    created = store.save_bot("field-scout-1", {
        "name": "外勤侦察",
        "shape": "grok-star",
        "color": "mint",
        "size": 64,
        "instructions": "优先检查外勤安全。",
        "role": "外勤巡逻",
        "capabilities": ["巡逻", "拍照"],
    })
    assert created["id"] == "field-scout-1" and created["size"] == 64
    assert created["capabilities"] == ["巡逻", "拍照"]

    updated = store.save_bot("field-scout-1", {
        "name": "外勤侦察二号",
        "shape": "grok-star",
        "color": "sky",
        "size": 48,
        "instructions": "更新说明。",
    })
    assert updated["name"] == "外勤侦察二号" and updated["color"] == "sky" and updated["size"] == 48

    for bad_id in ("", "BadUpper", "-leading", "has space", "a" * 65):
        with pytest.raises(ConversationError, match="invalid_bot_id"):
            store.save_bot(bad_id, {"name": "ok", "shape": "orb", "color": "blue"})
    with pytest.raises(ConversationError, match="invalid_bot_name"):
        store.save_bot("valid-id", {"name": " ", "shape": "orb", "color": "blue"})
    with pytest.raises(ConversationError, match="invalid_bot_name"):
        store.save_bot("valid-id", {"name": "x" * 33, "shape": "orb", "color": "blue"})
    with pytest.raises(ConversationError, match="invalid_bot_instructions"):
        store.save_bot("valid-id", {"name": "ok", "shape": "orb", "color": "blue", "instructions": "x" * 1601})
    for bad_size in (32, 100, True, "48"):
        with pytest.raises(ConversationError, match="invalid_bot_size"):
            store.save_bot("valid-id", {"name": "ok", "shape": "orb", "color": "blue", "size": bad_size})

    with pytest.raises(ConversationError, match="bot_delete_forbidden"):
        store.delete_bot("lingtu-default")
    with pytest.raises(ConversationError, match="bot_not_found"):
        store.delete_bot("missing-bot")

    assert store.delete_bot("field-scout-1") == {"deleted": True, "id": "field-scout-1"}
    for preset_id in ("inspection", "navigation", "maintenance"):
        assert store.delete_bot(preset_id)["deleted"] is True
    # Only lingtu-default remains; deleting it is still forbidden.
    with pytest.raises(ConversationError, match="bot_delete_forbidden"):
        store.delete_bot("lingtu-default")
    store.close()

    # Reopening preserves existing rows without re-seeding deleted presets.
    reopened = ConversationStore(db_path)
    assert [bot["id"] for bot in reopened.list_bots()["bots"]] == ["lingtu-default"]
    reopened.close()


def test_agent_planner_exposes_bot_crud_and_model_connection_test(agent, monkeypatch):
    import decision.tasks.conversation_inputs as conversation_inputs

    assert len(agent.list_bots()["bots"]) == 4
    saved = agent.save_bot("custom-bot", {"name": "测试助手", "shape": "orb", "color": "blue", "size": 64})
    assert saved["id"] == "custom-bot"
    assert agent.delete_bot("custom-bot") == {"deleted": True, "id": "custom-bot"}

    seen = []

    def fake_probe(config, provider, model=None):
        seen.append((config, provider, model))
        return {"ok": True, "provider": provider, "model": model or config.model}

    monkeypatch.setattr(conversation_inputs, "test_provider_connection", fake_probe, raising=False)
    res = agent.test_model_connection("openai", "gpt-4o-mini")
    assert res == {"ok": True, "provider": "openai", "model": "gpt-4o-mini"}
    assert seen[0][1:] == ("openai", "gpt-4o-mini")

    agent._llm_client = None
    with pytest.raises(ConversationError, match="agent_unavailable"):
        agent.test_model_connection("openai")


# ---------------------------------------------------------------------------
# 3 & 4. Explicit Turn Cancellation & Real-Time SSE Turn/Approval Events
# ---------------------------------------------------------------------------


def test_cancel_running_turn_cancels_approval_motion_and_emits_sse_events(agent, monkeypatch):
    sse_events: list[dict] = []
    gw = SimpleNamespace(push_event=sse_events.append)
    gw._on_agent_message = lambda msg: handle_agent_message(gw, msg)
    agent.on_system_modules({"GatewayModule": gw})

    agent_events: list[dict] = []
    agent.agent_event.subscribe(agent_events.append)

    entered = threading.Event()
    cancelled_motion: list[str] = []

    class FakePlanner:
        def instruction_revision(self):
            return 1

        def owned_instruction_status(self, run_id):
            return {"state": "RUNNING", "terminal": False, "stop_confirmed": False}

        def cancel_owned_instruction(self, run_id, reason):
            cancelled_motion.append(reason)
            return True

    agent._backends._system_modules["SemanticPlannerModule"] = FakePlanner()

    async def runner(on_event, invoke_tool, **kwargs):
        on_event({"type": "text_delta", "delta": "准备执行"})
        entered.set()
        await invoke_tool("navigate_to", {"x": 1, "y": 2}, "call-nav")
        return TurnResult("reply", "should not finish", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)

    cid = agent.create_conversation()["conversation_id"]
    receipt = agent.submit_conversation_message(
        cid, "run-1", "去前面", motion_guard=lambda admit, call_id: admit(),
    )
    assert entered.wait(1.0)
    # Wait for pending approval to be created.
    deadline = time.monotonic() + 2.0
    approvals = []
    while time.monotonic() < deadline and not approvals:
        approvals = agent.get_conversation(cid)["approvals"]
        time.sleep(0.01)
    assert approvals and approvals[0]["state"] == "pending"

    # Simulate an active owned run bound to this turn as well.
    run = agent._new_run("去前面")
    run.conversation_id = cid
    run.turn_id = receipt["turn_id"]
    run.motion_submitted = True

    cancelled = agent.cancel_conversation_turn(cid, receipt["turn_id"])
    assert cancelled["state"] == "cancelled"
    assert cancelled_motion == ["turn_cancelled"]
    assert agent._active_run.cancelled is True
    assert agent.get_conversation(cid)["approvals"][0]["state"] == "cancelled"

    # Idempotent double-click on terminal turn returns cleanly without error or extra SSE turn event.
    before_count = len(sse_events)
    again = agent.cancel_conversation_turn(cid, receipt["turn_id"])
    assert again["state"] == "cancelled"
    assert len(sse_events) == before_count

    turn_events = [evt for evt in sse_events if evt["type"] == "agent_turn"]
    approval_events = [evt for evt in sse_events if evt["type"] == "agent_approval"]
    assert [evt["turn"]["state"] for evt in turn_events] == ["running", "cancelled"]
    assert [evt["approval"]["state"] for evt in approval_events] == ["pending", "cancelled"]
    assert any(evt["type"] == "agent_turn" for evt in agent_events)
    assert any(evt["type"] == "agent_approval" for evt in agent_events)


def test_cancel_queued_turn_and_claim_queued_emit_turn_events(agent, monkeypatch):
    sse_events: list[dict] = []
    gw = SimpleNamespace(push_event=sse_events.append)
    gw._on_agent_message = lambda msg: handle_agent_message(gw, msg)
    agent.on_system_modules({"GatewayModule": gw})

    release = threading.Event()

    async def runner(text, **kwargs):
        if text == "first":
            while not release.is_set():
                await asyncio.sleep(0.01)
        return TurnResult("reply", f"done:{text}", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    cid = agent.create_conversation()["conversation_id"]
    first = agent.submit_conversation_message(cid, "m1", "first", enqueue=True)
    second = agent.submit_conversation_message(cid, "m2", "second", enqueue=True)
    third = agent.submit_conversation_message(cid, "m3", "third", enqueue=True)
    assert second["state"] == "queued" and third["state"] == "queued"

    cancelled = agent.cancel_conversation_turn(cid, second["turn_id"])
    assert cancelled["state"] == "cancelled"

    release.set()
    _wait_turn(agent, cid, first["turn_id"])
    _wait_turn(agent, cid, third["turn_id"])

    third_states = [
        evt["turn"]["state"]
        for evt in sse_events
        if evt["type"] == "agent_turn" and evt["turn"]["turn_id"] == third["turn_id"]
    ]
    assert third_states == ["queued", "running", "completed"]

    second_states = [
        evt["turn"]["state"]
        for evt in sse_events
        if evt["type"] == "agent_turn" and evt["turn"]["turn_id"] == second["turn_id"]
    ]
    assert second_states == ["queued", "cancelled"]


def test_decide_approval_emits_agent_approval_sse_event(agent, monkeypatch):
    sse_events: list[dict] = []
    gw = SimpleNamespace(push_event=sse_events.append)
    gw._on_agent_message = lambda msg: handle_agent_message(gw, msg)
    agent.on_system_modules({"GatewayModule": gw})

    async def runner(invoke_tool, **kwargs):
        await invoke_tool("navigate_to", {"x": 1, "y": 2}, "call-1")
        return TurnResult("reply", "denied", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    cid = agent.create_conversation()["conversation_id"]
    receipt = agent.submit_conversation_message(cid, "m1", "move")

    deadline = time.monotonic() + 2.0
    approvals = []
    while time.monotonic() < deadline and not approvals:
        approvals = agent.get_conversation(cid)["approvals"]
        time.sleep(0.01)
    assert approvals

    decision = agent.decide_conversation_approval(cid, approvals[0]["approval_id"], False)
    assert decision["state"] == "denied"
    _wait_turn(agent, cid, receipt["turn_id"])

    approval_states = [evt["approval"]["state"] for evt in sse_events if evt["type"] == "agent_approval"]
    assert approval_states == ["pending", "denied"]


# ---------------------------------------------------------------------------
# 5. Extracted conversation_runtime invariants
# ---------------------------------------------------------------------------


def test_runtime_instructions_and_conversation_id_passthrough(agent, monkeypatch):
    prompt = build_conversation_instructions(
        permission_mode="default",
        map_context=None,
        agent_status='{"state": "idle"}',
        persona="",
        preferences={"entries": []},
    )
    assert "get_runtime_mode" in prompt and "switch_runtime_mode" in prompt

    def without_cid(text, *, history):
        return None

    def with_cid(text, *, history, conversation_id=None):
        return None

    def with_kwargs(text, **kwargs):
        return None

    assert _supports_kwarg(without_cid, "conversation_id") is False
    assert _supports_kwarg(with_cid, "conversation_id") is True
    assert _supports_kwarg(with_kwargs, "conversation_id") is True

    seen_cids: list[str | None] = []

    async def runner(text, history, conversation_id=None, **kwargs):
        seen_cids.append(conversation_id)
        return TurnResult("reply", "ok", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    cid = agent.create_conversation()["conversation_id"]
    receipt = agent.submit_conversation_message(cid, "m-cid", "hi")
    _wait_turn(agent, cid, receipt["turn_id"])
    assert seen_cids == [cid]
