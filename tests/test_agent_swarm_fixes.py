"""Regression tests for the Agent, VisualServo, Codex/ACP, and SSE fixes."""

from __future__ import annotations

import asyncio
import json
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from decision.llm.acp import AcpClient
from decision.llm.client import LLMConfig
from decision.llm.codex_app_server import CodexAppServer
from decision.modules.agent_planner import AgentPlannerModule
from decision.modules.visual_servo import MODE_FOLLOW, MODE_IDLE, VisualServoModule
from decision.tasks.conversation import ConversationStore
from decision.tasks.sdk_agent import TurnResult
from gateway.services.agent.conversation_tools import workbench_tools
from gateway.services.host.event_handlers import handle_agent_message
from gateway.services.viewer.traffic import SSE_EVENT_TYPES
from runtime.msgs.nav import (
    NavigationGoalState,
    NavigationGoalStatus,
    NavigationState,
)


def _wait_turn(agent: AgentPlannerModule, cid: str, turn_id: str, timeout: float = 4.0) -> dict:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        turn = agent.get_conversation_turn(cid, turn_id)
        if turn["state"] not in {"running", "queued"}:
            return turn
        time.sleep(0.01)
    pytest.fail(f"turn {turn_id} did not settle (state={agent.get_conversation_turn(cid, turn_id)['state']})")


def _wait_approval(agent: AgentPlannerModule, cid: str, timeout: float = 3.0) -> dict:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        pending = [a for a in agent.get_conversation(cid)["approvals"] if a["state"] == "pending"]
        if pending:
            return pending[-1]
        time.sleep(0.01)
    pytest.fail("pending approval did not appear")


@pytest.fixture
def agent(tmp_path, monkeypatch):
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    mod = AgentPlannerModule(conversation_db_path=str(tmp_path / "conv.db"), timeout=3.0)
    mod._llm_client = SimpleNamespace(config=LLMConfig())
    monkeypatch.setattr(mod, "conversation_available", lambda: True)
    mod.setup()
    yield mod
    mod.stop()


def _start_confirmed_follow(servo: VisualServoModule) -> tuple[dict, str, str]:
    receipt = servo.start_follow(target_id="person-a", request_id="req-follow-1", client_id="test")
    assert receipt["accepted"] is True
    assert servo._mode == MODE_FOLLOW
    servo._last_goal_time = 0.0
    assert servo._publish_goal_from_3d((3.0, 0.0, 0.0)) is True
    task_id = servo._navigation_task_id
    assert task_id is not None
    req_id = servo._goal_requests[task_id]
    return receipt, task_id, req_id


# --- P0 #9: VisualServo E-stop cancellation ---


def test_follow_cancel_for_estop():
    servo = VisualServoModule(product_session_id="sess-1")
    servo.setup()
    cancels = []
    servo.goal_cancel.subscribe(cancels.append)
    try:
        ref, task_id, req_id = _start_confirmed_follow(servo)
        result = servo.cancel_for_estop("estop")
        assert result["cancelled"] is True
        assert servo._mode == MODE_IDLE
        assert len(cancels) == 1
        assert task_id in cancels[0].task_ids

        # Simulate native CANCELLED arriving; follow task reaches terminal cancelled.
        servo._on_navigation_goal_status(
            NavigationGoalStatus(
                boot_id="nav",
                sequence=1,
                task_id=task_id,
                request_id=req_id,
                state=int(NavigationGoalState.CANCELLED),
                reason="estop",
            )
        )
        view = servo.get_follow_task(ref["follow_task_id"], "sess-1")
        assert view["state"] == "cancelled" and view["terminal"] is True

        # After E-stop release, servo stays idle and does not auto-resume motion.
        servo.navigation_state._deliver(NavigationState(boot_id="nav", sequence=2, authority="none"))
        assert servo._mode == MODE_IDLE
        assert servo.cancel_for_estop("estop")["cancelled"] is False
    finally:
        servo.stop()


def test_follow_stops_on_estop_status():
    servo = VisualServoModule(product_session_id="sess-2")
    servo.setup()
    try:
        ref, task_id, req_id = _start_confirmed_follow(servo)
        servo._on_navigation_goal_status(
            NavigationGoalStatus(
                boot_id="nav",
                sequence=1,
                task_id=task_id,
                request_id=req_id,
                state=int(NavigationGoalState.CANCELLED),
                reason="estop",
            )
        )
        assert servo._mode == MODE_IDLE
        view = servo.get_follow_task(ref["follow_task_id"], "sess-2")
        assert view["state"] == "cancelled" and view["terminal"] is True
    finally:
        servo.stop()


def test_follow_stops_on_estop_reject():
    servo = VisualServoModule(product_session_id="sess-3")
    servo.setup()
    try:
        ref, task_id, req_id = _start_confirmed_follow(servo)
        servo._on_goal_status(
            {
                "action": "visual_servo",
                "task_id": task_id,
                "request_id": req_id,
                "accepted": False,
                "state": "rejected",
                "reason": "estop_active",
            }
        )
        assert servo._mode == MODE_IDLE
        view = servo.get_follow_task(ref["follow_task_id"], "sess-3")
        assert view["state"] == "cancelled" and view["terminal"] is True
    finally:
        servo.stop()


def test_follow_stops_on_nav_state_estop():
    servo = VisualServoModule(product_session_id="sess-4")
    servo.setup()
    try:
        ref = servo.start_follow(description="person in red", client_id="agent", require_confirmation=True)
        assert ref["accepted"] is True
        servo.navigation_state._deliver(
            NavigationState(boot_id="nav", sequence=1, authority="estop", hold_reason="estop_latched")
        )
        assert servo._mode == MODE_IDLE
        view = servo.get_follow_task(ref["follow_task_id"], "sess-4")
        assert view["state"] == "cancelled" and view["terminal"] is True

        # Releasing E-stop keeps servo idle.
        servo.navigation_state._deliver(NavigationState(boot_id="nav", sequence=2, authority="none"))
        assert servo._mode == MODE_IDLE
    finally:
        servo.stop()


# --- P0 #10: Domain motion gating & cancellation ---


def test_domain_nav_gated_and_cancelled(agent, monkeypatch):
    pytest.importorskip("agents")
    cancel_calls = []
    goals_mod = SimpleNamespace(
        submit_cancel=lambda reason, *, task_id, request_id: cancel_calls.append((task_id, reason, request_id))
        or {"accepted": True, "task_id": task_id}
    )
    agent.on_system_modules({"nav.goals": goals_mod})

    domain_tools = [
        {
            "type": "function",
            "writes": True,
            "function": {
                "name": "start_navigation",
                "description": "start nav",
                "parameters": {"type": "object", "properties": {"x": {"type": "number"}, "y": {"type": "number"}}, "required": ["x", "y"]},
            },
        },
        {
            "type": "function",
            "writes": False,
            "function": {
                "name": "get_navigation_status",
                "description": "status",
                "parameters": {"type": "object", "properties": {"task_id": {"type": "string"}}, "required": ["task_id"]},
            },
        },
    ]

    received_runs = []
    started = threading.Event()
    release = threading.Event()
    next_task = [42]

    async def invoke_domain(name, args, *, run_id="", conversation_id="", turn_id=""):
        received_runs.append((name, run_id, conversation_id, turn_id))
        if name == "start_navigation":
            tid = f"nav-task-{next_task[0]}"
            next_task[0] += 1
            return {"accepted": True, "task_id": tid}
        return {"found": True, "task_id": args["task_id"], "status": {"terminal": True, "state_name": "SUCCESS"}}

    # Without motion_guard, start_navigation must be rejected.
    async def runner_no_guard(invoke_tool, **kwargs):
        out = json.loads(await invoke_tool("start_navigation", {"x": 1.0, "y": 2.0}, "c-ng"))
        assert out["accepted"] is False and out["reason"] == "motion_guard_unavailable"
        return TurnResult("reply", "blocked", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner_no_guard)
    cid = agent.create_conversation()["conversation_id"]
    turn_ng = agent.submit_conversation_message(
        cid, "m-ng", "去点1", permission_mode="full_access", domain_tools=domain_tools, invoke_domain_tool=invoke_domain
    )
    assert _wait_turn(agent, cid, turn_ng["turn_id"])["state"] == "failed"
    assert received_runs == []

    # With motion_guard: admits real run_id, blocks overlapping start, and cancels native task on turn cancel.
    async def runner_cancel(invoke_tool, **kwargs):
        first = await invoke_tool("start_navigation", {"x": 1.0, "y": 2.0}, "c-1")
        assert first["accepted"] is True
        second = json.loads(await invoke_tool("start_navigation", {"x": 3.0, "y": 4.0}, "c-2"))
        assert second["accepted"] is False and second["reason"] == "task_active"
        started.set()
        while not release.is_set():
            await asyncio.sleep(0.01)
        return TurnResult("reply", "ok", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner_cancel)
    rec = agent.submit_conversation_message(
        cid,
        "m-nav",
        "去目标点",
        permission_mode="full_access",
        motion_guard=lambda admit, _cid: admit(),
        domain_tools=domain_tools,
        invoke_domain_tool=invoke_domain,
    )
    assert started.wait(2.0)
    try:
        assert len(received_runs) == 1
        assert received_runs[0][1] == agent._active_run.run_id
        assert agent._active_run.domain_task_id == "nav-task-42"
        agent.cancel_conversation_turn(cid, rec["turn_id"])
        assert len(cancel_calls) == 1 and cancel_calls[0][0] == "nav-task-42"
    finally:
        release.set()
    assert _wait_turn(agent, cid, rec["turn_id"])["state"] == "cancelled"

    # Confirm stop via native event, then verify done(success=True) passes completion_check after terminal status.
    agent._on_navigation_goal_status(
        NavigationGoalStatus(
            boot_id="nav",
            sequence=1,
            task_id="nav-task-42",
            request_id="req-42",
            state=int(NavigationGoalState.CANCELLED),
        )
    )
    assert json.loads(agent.get_agent_status())["stop_confirmed"] is True

    async def runner_done(invoke_tool, completion_check, **kwargs):
        started_res = await invoke_tool("start_navigation", {"x": 1.0, "y": 2.0}, "c-done-1")
        assert completion_check() is not None  # still running
        await invoke_tool("get_navigation_status", {"task_id": started_res["task_id"]}, "c-done-2")
        assert completion_check() is None
        return TurnResult("task_complete", "已到达目标。", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner_done)
    rec2 = agent.submit_conversation_message(
        cid,
        "m-done",
        "去点2",
        permission_mode="full_access",
        motion_guard=lambda admit, _cid: admit(),
        domain_tools=domain_tools,
        invoke_domain_tool=invoke_domain,
    )
    done_turn = _wait_turn(agent, cid, rec2["turn_id"])
    assert done_turn["state"] == "completed" and done_turn["kind"] == "task_complete"


def test_domain_inspect_cancel_on_turn(agent, monkeypatch):
    pytest.importorskip("agents")
    inspect_cancels = []
    inspection_mod = SimpleNamespace(
        cancel_task=lambda *, task_id, reason, request_id: inspect_cancels.append((task_id, reason, request_id)) or True
    )
    agent.on_system_modules({"nav.inspection": inspection_mod})

    domain_tools = [
        {
            "type": "function",
            "writes": True,
            "function": {
                "name": "start_inspection_route",
                "description": "start inspection",
                "parameters": {"type": "object", "properties": {"route_id": {"type": "string"}}, "required": ["route_id"]},
            },
        }
    ]
    started = threading.Event()
    release = threading.Event()

    async def invoke_domain(name, args, *, run_id="", conversation_id="", turn_id=""):
        assert run_id
        return {"ok": True, "accepted": True, "task_id": "insp-task-9"}

    async def runner(invoke_tool, **kwargs):
        res = await invoke_tool("start_inspection_route", {"route_id": "r1"}, "c-insp")
        assert res["accepted"] is True
        started.set()
        while not release.is_set():
            await asyncio.sleep(0.01)
        return TurnResult("reply", "ok", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    cid = agent.create_conversation()["conversation_id"]
    rec = agent.submit_conversation_message(
        cid,
        "m-insp",
        "开始巡检",
        permission_mode="full_access",
        motion_guard=lambda admit, _cid: admit(),
        domain_tools=domain_tools,
        invoke_domain_tool=invoke_domain,
    )
    assert started.wait(2.0)
    try:
        agent.cancel_conversation_turn(cid, rec["turn_id"])
        assert len(inspect_cancels) == 1 and inspect_cancels[0][0] == "insp-task-9"
    finally:
        release.set()
    assert _wait_turn(agent, cid, rec["turn_id"])["state"] == "cancelled"


# --- P0 #11: switch_runtime_mode safety & lease gating ---


@pytest.mark.asyncio
async def test_switch_mode_blocked_on_estop():
    controller = SimpleNamespace(switch_mode=Mock())
    gw = SimpleNamespace(
        _mode_controller=controller,
        _state_lock=threading.RLock(),
        _navigation_state={"authority": "estop"},
        _lease=None,
    )
    _, invoke = workbench_tools(gw, client_id="web")
    res = await invoke("switch_runtime_mode", {"mode": "nav", "map_name": "hall"})
    assert res["ok"] is False and res["error"] == "safety_stop"
    controller.switch_mode.assert_not_called()


@pytest.mark.asyncio
async def test_switch_mode_blocked_on_lease():
    controller = SimpleNamespace(switch_mode=Mock())
    lease = SimpleNamespace(check=lambda cid: cid == "owner-a", to_dict=lambda: {"holder": "owner-a"})
    gw = SimpleNamespace(
        _mode_controller=controller,
        _state_lock=threading.RLock(),
        _navigation_state=None,
        _lease=lease,
    )
    _, invoke = workbench_tools(gw, client_id="other-b")
    res = await invoke("switch_runtime_mode", {"mode": "map"})
    assert res["ok"] is False and res["error"] == "control_lease"
    controller.switch_mode.assert_not_called()


# --- P0 #12: E-stop cancels queued turns, pending approvals, and follow ---


def test_estop_cancels_queue_and_approvals(agent, monkeypatch):
    pytest.importorskip("agents")
    servo = VisualServoModule(product_session_id="sess-estop")
    servo.setup()
    servo.start_follow(description="person in blue", client_id="agent", require_confirmation=True)
    agent.on_system_modules({"VisualServoModule": servo})

    turn_calls = []

    async def runner(text, invoke_tool, **kwargs):
        turn_calls.append(text)
        if text == "first-turn":
            await invoke_tool("remember_preference", {"content": "prefer quiet"}, "call-pref")
        return TurnResult("reply", f"done:{text}", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    cid = agent.create_conversation()["conversation_id"]
    t1 = agent.submit_conversation_message(cid, "m1", "first-turn", permission_mode="default")
    approval = _wait_approval(agent, cid)
    assert approval["state"] == "pending"

    t2 = agent.submit_conversation_message(cid, "m2", "second-queued", enqueue=True, permission_mode="full_access")
    assert t2["state"] == "queued"

    # Trigger E-stop via navigation_state transition.
    agent.navigation_state._deliver(
        NavigationState(boot_id="nav", sequence=1, authority="estop", hold_reason="estop_latched")
    )
    assert _wait_turn(agent, cid, t1["turn_id"])["state"] == "cancelled"
    assert _wait_turn(agent, cid, t2["turn_id"])["state"] == "cancelled"
    snap = agent.get_conversation(cid)
    assert all(a["state"] == "cancelled" for a in snap["approvals"])
    assert servo._mode == MODE_IDLE

    # Wait past the 100ms queue poll interval to confirm Turn 2 never auto-starts.
    time.sleep(0.25)
    assert turn_calls == ["first-turn"]

    # Repeated estop ticks while already latched must not cancel a read-only chat turn.
    t3 = agent.submit_conversation_message(cid, "m3", "chat-while-estop", permission_mode="read_only")
    agent.navigation_state._deliver(
        NavigationState(boot_id="nav", sequence=2, authority="estop", hold_reason="estop_latched")
    )
    assert _wait_turn(agent, cid, t3["turn_id"])["state"] == "completed"
    servo.stop()


# --- P0 #13, P1 #29, P2 #55: Codex approval timeout, streaming, and tool message update ---


def _codex_stub_script(mode: str, log_path: str) -> str:
    return f"""
import json, pathlib, sys
mode = {mode!r}
log = pathlib.Path({log_path!r})
for line in sys.stdin:
    m = json.loads(line)
    mid = m.get("id")
    method = m.get("method")
    if method == "initialize":
        print(json.dumps({{"jsonrpc":"2.0","id":mid,"result":{{}}}}), flush=True)
    elif method == "account/read":
        print(json.dumps({{"jsonrpc":"2.0","id":mid,"result":{{"account":{{"type":"chatgpt"}}}}}}), flush=True)
    elif method == "thread/start":
        print(json.dumps({{"jsonrpc":"2.0","id":mid,"result":{{"thread":{{"id":"th-1"}}}}}}), flush=True)
    elif method == "turn/start":
        print(json.dumps({{"jsonrpc":"2.0","id":mid,"result":{{"turn":{{"id":"tu-1"}}}}}}), flush=True)
        if mode == "stream":
            for chunk in ("hello ", "codex ", "stream"):
                print(json.dumps({{"jsonrpc":"2.0","method":"item/agentMessage/delta","params":{{"threadId":"th-1","delta":chunk}}}}), flush=True)
            print(json.dumps({{"jsonrpc":"2.0","method":"turn/completed","params":{{"threadId":"th-1","turn":{{"id":"tu-1","status":"completed"}}}}}}), flush=True)
        elif mode in ("approval_timeout", "approval_decide"):
            print(json.dumps({{"jsonrpc":"2.0","id":99,"method":"item/commandExecution/requestApproval","params":{{"command":"ls"}}}}), flush=True)
            for reply_line in sys.stdin:
                rm = json.loads(reply_line)
                if rm.get("id") == 99:
                    dec = (rm.get("result") or {{}}).get("decision", "")
                    with log.open("a", encoding="utf-8") as fh:
                        fh.write(dec + "\\n")
                    if mode == "approval_decide":
                        print(json.dumps({{"jsonrpc":"2.0","method":"item/agentMessage/delta","params":{{"threadId":"th-1","delta":"decision:" + dec}}}}), flush=True)
                        print(json.dumps({{"jsonrpc":"2.0","method":"turn/completed","params":{{"threadId":"th-1","turn":{{"id":"tu-1","status":"completed"}}}}}}), flush=True)
                    break
    elif method == "turn/interrupt":
        print(json.dumps({{"jsonrpc":"2.0","id":mid,"result":{{}}}}), flush=True)
"""


def _make_fake_codex_server(tmp_path, mode: str) -> tuple[CodexAppServer, object]:
    log_path = tmp_path / f"codex_decisions_{mode}.log"
    script_path = tmp_path / f"codex_stub_{mode}.py"
    script_path.write_text(_codex_stub_script(mode, str(log_path)), encoding="utf-8")
    server = CodexAppServer(command=sys.executable)

    def _start_stub():
        if server._process is not None and server._process.poll() is None:
            return
        import queue
        import subprocess

        server._clear_threads()
        server._process = subprocess.Popen(
            [sys.executable, str(script_path)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
        )
        server._messages = queue.Queue()
        server._initialized = False
        server._reader = threading.Thread(target=server._read_output, daemon=True)
        server._reader.start()
        server._request("initialize", {}, timeout=5.0)
        server._initialized = True

    server._start = _start_stub  # type: ignore[method-assign]
    return server, log_path


def test_codex_streaming_two_deltas(tmp_path, monkeypatch):
    pytest.importorskip("agents")
    import decision.llm.codex_app_server as codex_mod

    server, _ = _make_fake_codex_server(tmp_path, "stream")
    monkeypatch.setattr(codex_mod, "app_server", server)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    mod = AgentPlannerModule(conversation_db_path=str(tmp_path / "stream.db"), timeout=5.0)
    mod._llm_client = SimpleNamespace(config=LLMConfig())
    monkeypatch.setattr(mod, "conversation_available", lambda: True)
    mod.setup()
    try:
        cid = mod.create_conversation()["conversation_id"]
        rec = mod.submit_conversation_message(
            cid, "m-stream", "hi codex", model="codex:gpt-6.2-astra", permission_mode="default"
        )
        turn = _wait_turn(mod, cid, rec["turn_id"], timeout=5.0)
        assert turn["state"] == "completed", turn
        assert turn["text"] == "hello codex stream"
    finally:
        mod.stop()
        server.close()


def test_codex_timeout_during_approval(tmp_path, monkeypatch):
    pytest.importorskip("agents")
    import decision.llm.codex_app_server as codex_mod

    server, log_path = _make_fake_codex_server(tmp_path, "approval_timeout")
    monkeypatch.setattr(codex_mod, "app_server", server)
    # Pre-warm subprocess so process spawn time does not consume the turn timeout.
    assert server.status(refresh=True)["connected"] is True
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    mod = AgentPlannerModule(conversation_db_path=str(tmp_path / "timeout.db"), timeout=1.0)
    mod._llm_client = SimpleNamespace(config=LLMConfig())
    monkeypatch.setattr(mod, "conversation_available", lambda: True)
    mod.setup()
    try:
        cid = mod.create_conversation()["conversation_id"]
        rec = mod.submit_conversation_message(
            cid, "m-to", "run command", model="codex:gpt-6.2-astra", permission_mode="default"
        )
        approval = _wait_approval(mod, cid, timeout=5.0)
        assert approval["state"] == "pending"

        # Let turn time out; must NOT deadlock CodexAppServer.
        turn = _wait_turn(mod, cid, rec["turn_id"], timeout=8.0)
        assert turn["state"] == "failed"
        snap = mod.get_conversation(cid)
        assert snap["approvals"][0]["state"] == "cancelled"
        assert log_path.read_text(encoding="utf-8").strip() == "decline"

        # Approval tool message must also leave the pending/started state (#55).
        tool_msg = next(m for m in snap["messages"] if m["id"] == f"approval-{approval['approval_id']}")
        assert tool_msg["metadata"]["status"] == "cancelled"
        assert tool_msg["metadata"]["activity_state"] == "cancelled"

        # Server locks must be released so subsequent status RPC succeeds immediately.
        status = server.status(refresh=True)
        assert status["connected"] is True and not status.get("busy")
    finally:
        mod.stop()
        server.close()


@pytest.mark.parametrize(
    ("approved", "expected_decision", "expected_status", "expected_state"),
    [
        (True, "accept", "completed", "approved"),
        (False, "decline", "failed", "denied"),
    ],
)
def test_codex_approval_msg_updates(tmp_path, monkeypatch, approved, expected_decision, expected_status, expected_state):
    pytest.importorskip("agents")
    import decision.llm.codex_app_server as codex_mod

    server, log_path = _make_fake_codex_server(tmp_path, "approval_decide")
    monkeypatch.setattr(codex_mod, "app_server", server)
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    mod = AgentPlannerModule(conversation_db_path=str(tmp_path / "decide.db"), timeout=5.0)
    mod._llm_client = SimpleNamespace(config=LLMConfig())
    monkeypatch.setattr(mod, "conversation_available", lambda: True)
    published = []
    mod.agent_message.subscribe(published.append)
    mod.setup()
    try:
        cid = mod.create_conversation()["conversation_id"]
        rec = mod.submit_conversation_message(
            cid, "m-ok", "run ls", model="codex:gpt-6.2-astra", permission_mode="default"
        )
        approval = _wait_approval(mod, cid, timeout=3.0)
        mod.decide_conversation_approval(cid, approval["approval_id"], approved)
        turn = _wait_turn(mod, cid, rec["turn_id"], timeout=5.0)
        assert turn["state"] == "completed" and f"decision:{expected_decision}" in turn["text"]
        assert log_path.read_text(encoding="utf-8").strip() == expected_decision

        snap = mod.get_conversation(cid)
        msg_id = f"approval-{approval['approval_id']}"
        tool_msg = next(m for m in snap["messages"] if m["id"] == msg_id)
        assert tool_msg["text"] != "等待确认外部 Agent 操作"
        assert tool_msg["metadata"]["status"] == expected_status
        assert tool_msg["metadata"]["activity_state"] == expected_status
        assert tool_msg["metadata"]["state"] == expected_state
        approval_events = [ev for ev in published if ev.get("id") == msg_id]
        assert approval_events[-1]["metadata"]["status"] == expected_status
    finally:
        mod.stop()
        server.close()


# --- P1 #30: AcpClient read_only enforcement & off-loop approval ---


def _acp_perm_script() -> str:
    return (
        "import sys,json\n"
        "for line in sys.stdin:\n"
        " m=json.loads(line); i=m.get('id'); method=m.get('method')\n"
        " if method=='initialize': print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'protocolVersion':1}}),flush=True)\n"
        " elif method=='session/new': print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'sessionId':'s'}}),flush=True)\n"
        " elif method=='session/prompt':\n"
        "  print(json.dumps({'jsonrpc':'2.0','id':9,'method':'session/request_permission','params':{'options':[{'optionId':'allow_once'}]}}),flush=True)\n"
        "  for reply in sys.stdin:\n"
        "   r=json.loads(reply)\n"
        "   if r.get('id')==9:\n"
        "    out=(r.get('result') or {}).get('outcome',{}).get('outcome','')\n"
        "    print(json.dumps({'jsonrpc':'2.0','method':'session/update','params':{'sessionId':'s','update':{'sessionUpdate':'agent_message_chunk','content':{'type':'text','text':'outcome:' + out}}}}),flush=True)\n"
        "    print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'stopReason':'end_turn'}}),flush=True); break\n"
    )


def test_acp_read_only_declines_perm():
    config = LLMConfig(
        backend="acp",
        model="grok",
        command=sys.executable,
        command_args=("-c", _acp_perm_script()),
        timeout_sec=5,
        max_retries=0,
    )
    handler = Mock(return_value="accept")
    reply = asyncio.run(
        AcpClient(config).chat(
            [{"role": "user", "content": "edit"}],
            permission_mode="read_only",
            approval_handler=handler,
        )
    )
    assert reply == "outcome:cancelled"
    handler.assert_not_called()


@pytest.mark.asyncio
async def test_acp_approval_off_loop():
    config = LLMConfig(
        backend="acp",
        model="grok",
        command=sys.executable,
        command_args=("-c", _acp_perm_script()),
        timeout_sec=15,
        max_retries=0,
    )
    entered = threading.Event()
    release = threading.Event()
    ticks_ready = asyncio.Event()
    ticks = 0

    def slow_handler(_msg):
        entered.set()
        release.wait(timeout=10.0)
        return "accept"

    async def heartbeat():
        nonlocal ticks
        while not release.is_set():
            ticks += 1
            if ticks >= 3:
                ticks_ready.set()
            await asyncio.sleep(0.01)

    chat_task = asyncio.create_task(
        AcpClient(config).chat(
            [{"role": "user", "content": "edit"}],
            permission_mode="default",
            approval_handler=slow_handler,
        )
    )
    beat_task = asyncio.create_task(heartbeat())
    try:
        assert await asyncio.to_thread(entered.wait, 10.0)
        await asyncio.wait_for(ticks_ready.wait(), timeout=5.0)
        assert ticks >= 3  # Event loop stayed responsive during blocking approval wait.
    finally:
        release.set()
    reply = await chat_task
    await beat_task
    assert reply == "outcome:selected"


# --- P1 #31: agent_thought SSE event ---


def test_agent_thought_sse_preserved():
    assert "agent_thought" in SSE_EVENT_TYPES
    pushed = []
    gw = SimpleNamespace(push_event=pushed.append)
    handle_agent_message(
        gw,
        {
            "event_type": "agent_thought",
            "conversation_id": "conv-1",
            "turn_id": "turn-1",
            "text": "checking map",
            "stage": "深度思考中",
            "done": False,
            "duration_ms": 42,
        },
    )
    assert len(pushed) == 1
    assert pushed[0]["type"] == "agent_thought"
    assert pushed[0]["turn_id"] == "turn-1"
    assert pushed[0]["text"] == "checking map"
    assert pushed[0]["stage"] == "深度思考中"
    assert pushed[0]["done"] is False
    assert pushed[0]["duration_ms"] == 42


# --- P1 #32: forget_robot_memory & forget_bot_memory ---


def test_forget_robot_and_bot_memory(agent, monkeypatch):
    pytest.importorskip("agents")
    store = agent._conversation_store()
    robot_mem = store.remember_robot_memory(
        layer="spatial", content="east gate", source="op", domain="robot", owner_id="robot-1"
    )["memory"]
    bot_mem = store.remember_bot_memory(
        layer="procedural", content="check lidar first", source="op", owner_id="inspection"
    )["memory"]

    # Scope/owner checks must return structured error dicts instead of raising IndexError.
    assert store.forget_robot_memory(
        memory_id=robot_mem["id"], old_content=robot_mem["content"], domain="bot", owner_id="robot-1"
    )["error"] == "robot_memory_scope_mismatch"
    assert store.forget_robot_memory(
        memory_id=robot_mem["id"], old_content=robot_mem["content"], domain="robot", owner_id="other"
    )["error"] == "robot_memory_owner_mismatch"

    # End-to-end through conversation runtime tool execution.
    monkeypatch.setenv("LINGTU_ROBOT_ID", "robot-1")

    async def runner(invoke_tool, **kwargs):
        r1 = await invoke_tool("forget_robot_memory", {"memory_id": robot_mem["id"], "old_content": "east gate"}, "f1")
        r2 = await invoke_tool("forget_bot_memory", {"memory_id": bot_mem["id"], "old_content": "check lidar first"}, "f2")
        assert r1["removed"] is True and r2["removed"] is True
        return TurnResult("reply", "已遗忘记忆。", [])

    monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
    cid = agent.create_conversation(bot_id="inspection")["conversation_id"]
    rec = agent.submit_conversation_message(cid, "m-forget", "忘记这些记忆", permission_mode="full_access")
    assert _wait_turn(agent, cid, rec["turn_id"])["state"] == "completed"
    assert store.read_robot_memory(domain="robot", owner_id="robot-1")["memories"] == []
    assert store.read_bot_memory(owner_id="inspection")["memories"] == []


# --- P1 #33: get_conversation active_run scoping & terminal filtering ---


def test_get_conv_filters_active_run(agent):
    cid_a = agent.create_conversation()["conversation_id"]
    cid_b = agent.create_conversation()["conversation_id"]

    run = agent._new_run("navigate to kitchen")
    run.conversation_id = cid_a
    run.state = "running"
    run.motion_submitted = True

    assert agent.get_conversation(cid_a)["active_run"]["run_id"] == run.run_id
    assert agent.get_conversation(cid_b)["active_run"] is None

    # Cancelled with unconfirmed stop stays visible only on owning conversation.
    run.state = "cancelled"
    run.cancelled = True
    run.domain_task_id = "nav-9"
    run.domain_completion_reported = False
    assert agent.get_conversation(cid_a)["active_run"]["run_id"] == run.run_id
    assert agent.get_conversation(cid_b)["active_run"] is None

    # Once stop is confirmed, active_run becomes None everywhere.
    run.domain_completion_reported = True
    assert agent.get_conversation(cid_a)["active_run"] is None
    assert agent.get_conversation(cid_b)["active_run"] is None

    # Terminal done run must never appear as active_run.
    run.state = "done"
    assert agent.get_conversation(cid_a)["active_run"] is None
    assert agent.get_conversation(cid_b)["active_run"] is None


# --- P2 #54: approval payload exposes tool_call_id ---


def test_approval_exposes_tool_call_id(tmp_path):
    store = ConversationStore(tmp_path / "approvals.db")
    try:
        cid = store.create()["conversation_id"]
        turn, _ = store.accept(cid, "m-app", "do two calls", None)
        a1 = store.request_approval(cid, turn["turn_id"], "call-1", "start_navigation", {"x": 1, "y": 2})
        a2 = store.request_approval(cid, turn["turn_id"], "call-2", "start_navigation", {"x": 3, "y": 4})
        assert a1["tool_call_id"] == "call-1"
        assert a2["tool_call_id"] == "call-2"
        snap_approvals = store.snapshot(cid)["approvals"]
        assert [a["tool_call_id"] for a in snap_approvals] == ["call-1", "call-2"]
        decided = store.decide_approval(cid, a2["approval_id"], True)
        assert decided["tool_call_id"] == "call-2"
    finally:
        store.close()
