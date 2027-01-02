"""Ordinary HTTP instructions cross the real Agent loop into owned domain tasks.

The model, native navigation endpoint, and vision verdicts are controlled test
doubles.  These tests prove task ownership and state flow; they are not model,
geometry, simulator, or robot evidence.
"""

from __future__ import annotations

import asyncio
import json
import time
from types import SimpleNamespace

import pytest
from tests.decision.test_semantic_target_verification import harness

from decision.modules.agent_planner import AgentPlannerModule
from gateway.gateway_module import GatewayModule
from gateway.schemas import InstructionRequest


def _endpoint(gateway, path: str, method: str | None = None):
    return next(
        route.endpoint
        for route in gateway._app.routes
        if route.path == path and (method is None or method.upper() in (getattr(route, "methods", None) or ()))
    )


def _tool(name: str, **arguments) -> dict:
    if name == "done":
        arguments.setdefault("success", True)
    return {
        "tool_calls": [{
            "id": f"test-{name}",
            "function": {"name": name, "arguments": json.dumps(arguments)},
        }]
    }


def _scripted_model(*responses: dict):
    remaining = iter(responses)
    calls: list[list[dict]] = []

    async def chat_with_tools(messages, **_kwargs):
        calls.append(messages)
        return next(remaining)

    return SimpleNamespace(chat_with_tools=chat_with_tools), calls


@pytest.fixture
def app(harness, monkeypatch):
    monkeypatch.setattr(AgentPlannerModule, "_init_llm", lambda self: None)
    agent = AgentPlannerModule(llm_backend="mock", timeout=10.0)
    agent.setup()
    agent.on_system_modules({"SemanticPlannerModule": harness.module})

    gateway = GatewayModule()
    gateway.setup()
    gateway._all_modules = {
        "AgentPlannerModule": agent,
        "SemanticPlannerModule": harness.module,
    }
    yield SimpleNamespace(gateway=gateway, agent=agent, semantic=harness)
    gateway.stop()
    agent.stop()


def test_find_water_bottle_requires_owned_motion_and_visual_confirmation(app):
    """The real AgentLoop cannot report success at native arrival alone."""
    h = app.semantic
    h.module._goal_resolver.fast_resolve.return_value = SimpleNamespace(
        confidence=1.0,
        candidate_id="bottle-1",
        action="navigate",
    )
    h.observe(100.01, object_id="bottle-1", label="bottle")
    model, calls = _scripted_model(
        _tool("find_object", target="water bottle"),
        _tool("done", summary="water bottle visually confirmed"),
    )
    app.agent._llm_client = model
    h.goal_sent.clear()

    submit = _endpoint(app.gateway, "/api/v1/instruction")
    receipt = asyncio.run(submit(InstructionRequest(
        text="帮我找一瓶水",
        request_id="find-water-1",
        client_id="integration-test",
    )))
    run = app.agent._active_run

    assert receipt["executor"] == "agent"
    assert receipt["run_id"] == run.run_id
    assert h.goal_sent.wait(3.0)
    # Wait for agent_loop to unwind submit_owned_instruction before triggering arrival.
    sync_deadline = time.monotonic() + 2.0
    while not run.motion_submitted and time.monotonic() < sync_deadline:
        time.sleep(0.01)
    assert len(calls) == 1
    assert run.motion_attempted is True
    assert run.motion_submitted is True
    assert run.motion_success is False

    h.reach()
    assert run.future.done() is False
    h.observe(100.1, object_id="bottle-1", label="bottle")
    h.await_request()
    h.reply("match")
    assert run.future.done() is False
    h.observe(100.7, object_id="bottle-1", label="bottle")
    h.await_request()
    h.reply("match")
    run.future.result(timeout=3.0)

    query = _endpoint(app.gateway, "/api/v1/agent/runs/{run_id}")
    status = asyncio.run(query(run.run_id))
    assert len(calls) == 2
    assert status["found"] is True
    assert status["state"] == "done"
    assert status["motion_success"] is True
    assert status["navigation"]["success"] is True

