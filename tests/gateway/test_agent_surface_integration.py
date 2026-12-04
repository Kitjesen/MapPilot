"""Tests for Agent tool gating, preference approvals, and semantic profile wiring."""

from __future__ import annotations

import json
import time
from types import SimpleNamespace

import pytest

pytest.importorskip("agents")

from decision.llm.client import LLMConfig
from decision.modules.agent_planner import AgentPlannerModule
from decision.tasks.sdk_agent import TurnResult
from gateway.services.conversation_tools import workbench_tools
from lingtu.assembly.build_scripts import product_native_build_scripts
from lingtu.assembly.compile_plan import compile_profile_run_plan, host_builder_from_run_plan
from lingtu.assembly.host.wiring.connect import full_stack_wire_specs
from perception.surface_semantics_module import SurfaceSemanticsModule


def _make_surface_stub(state: dict | None = None) -> SurfaceSemanticsModule:
    backing = state if state is not None else {
        "ok": True,
        "available": True,
        "runtime": "rust",
        "active": True,
        "description": "Dirt mountain trail beside wet grass and puddle",
        "labels": {
            "dirt_path": {"risk": 0.0, "steppable": 1.0, "preferred_area": 1.0},
            "grass": {"risk": 0.25, "steppable": 1.0, "preferred_area": 0.0},
            "water_puddle": {"risk": 1.0, "steppable": 0.0, "preferred_area": 0.0},
        },
        "overrides": {},
        "instruction": "",
    }

    def query_fn(payload: dict) -> dict:
        if payload.get("op") == "get_status":
            return dict(backing)
        if payload.get("reset"):
            backing["overrides"] = {}
            backing["instruction"] = ""
        for item in payload.get("avoid", ()):
            backing["overrides"][item] = {"risk": 1.0, "steppable": 0.0, "preferred_area": 0.0}
        for item in payload.get("prefer", ()):
            backing["overrides"][item] = {"risk": 0.0, "steppable": 1.0, "preferred_area": 1.0}
        for item in payload.get("allow", ()):
            if item == "water_puddle":
                continue
            backing["overrides"][item] = {"risk": 0.1, "steppable": 1.0, "preferred_area": 0.0}
        if "instruction" in payload:
            backing["instruction"] = str(payload["instruction"])
        backing["calls"] = backing.get("calls", 0) + 1
        return dict(backing)

    return SurfaceSemanticsModule(query_fn=query_fn)


def _wait_turn(agent: AgentPlannerModule, cid: str, turn_id: str) -> dict:
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        turn = agent.get_conversation_turn(cid, turn_id)
        if turn["state"] != "running":
            return turn
        time.sleep(0.01)
    pytest.fail("conversation turn did not finish")


def _wait_approval(agent: AgentPlannerModule, cid: str) -> dict:
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        approvals = agent.get_conversation(cid).get("approvals", [])
        pending = [item for item in approvals if item.get("state") == "pending"]
        if pending:
            return pending[0]
        time.sleep(0.01)
    pytest.fail("pending approval did not appear")


def test_standard_profile_hides_camera_and_surface_tools() -> None:
    gw = SimpleNamespace(
        _all_modules={"AgentPlannerModule": object(), "nav.commands": object()},
        _enable_camera=False,
    )
    tools, _ = workbench_tools(gw)
    names = {tool["function"]["name"] for tool in tools}
    assert "get_surface_semantics" not in names
    assert "set_surface_preference" not in names
    assert "view_live_camera" not in names
    assert "capture_camera" not in names


@pytest.mark.asyncio
async def test_semantic_profile_exposes_surface_tools_without_duplicates() -> None:
    surface_mod = _make_surface_stub()
    try:
        gw = SimpleNamespace(
            _all_modules={
                "PerceptionModule": object(),
                "SurfaceSemanticsModule": surface_mod,
                "nav.goals": object(),
                "nav.commands": object(),
                "nav.skills": object(),
            },
            _enable_camera=True,
        )
        tools, invoke = workbench_tools(gw)
        names = [tool["function"]["name"] for tool in tools]
        assert len(names) == len(set(names))
        name_set = set(names)
        assert {"get_surface_semantics", "set_surface_preference"} <= name_set
        assert {"get_terrain_semantics", "set_terrain_preference"}.isdisjoint(name_set)

        read_def = next(item for item in tools if item["function"]["name"] == "get_surface_semantics")
        write_def = next(item for item in tools if item["function"]["name"] == "set_surface_preference")
        assert read_def["writes"] is False
        assert write_def["writes"] is True

        status = await invoke("get_surface_semantics", {})
        assert status["ok"] is True
        assert status["runtime"] == "rust"
    finally:
        surface_mod.stop()


def test_agent_surface_preference_approval_flow(tmp_path, monkeypatch) -> None:
    state: dict = {"ok": True, "available": True, "runtime": "rust", "overrides": {}, "instruction": "", "calls": 0}
    surface_mod = _make_surface_stub(state)
    try:
        agent = AgentPlannerModule(conversation_db_path=str(tmp_path / "conv.db"), timeout=3)
        agent._llm_client = SimpleNamespace(config=LLMConfig())
        monkeypatch.setattr(agent, "conversation_available", lambda: True)
        gw = SimpleNamespace(_all_modules={"SurfaceSemanticsModule": surface_mod}, _enable_camera=True)
        agent.on_system_modules({"SurfaceSemanticsModule": surface_mod, "GatewayModule": gw})
        tools, invoke = workbench_tools(gw)

        seen_instructions: list[str] = []

        async def runner(tools, invoke_tool, instructions, **kwargs):
            seen_instructions.append(instructions)
            assert {"get_surface_semantics", "set_surface_preference"} <= {
                t["function"]["name"] for t in tools
            }
            res = await invoke_tool(
                "set_surface_preference",
                {
                    "avoid": ["mud", "water_puddle"],
                    "prefer": ["dirt_path"],
                    "instruction": "Stay on firm dirt trail",
                },
                "pref-call-1",
            )
            return TurnResult("reply", json.dumps(res), [])

        monkeypatch.setattr("decision.tasks.sdk_agent.run_turn", runner)
        cid = agent.create_conversation()["conversation_id"]
        receipt = agent.submit_conversation_message(
            cid,
            "m-1",
            "避开泥地和水坑，走土路",
            permission_mode="default",
            domain_tools=tools,
            invoke_domain_tool=invoke,
        )
        approval = _wait_approval(agent, cid)
        assert approval["tool_name"] == "set_surface_preference"
        assert state["calls"] == 0

        agent.decide_conversation_approval(cid, approval["approval_id"], True)
        turn = _wait_turn(agent, cid, receipt["turn_id"])
        assert turn["state"] == "completed"
        assert state["calls"] == 1
        assert state["overrides"]["mud"]["risk"] == 1.0
        assert state["overrides"]["dirt_path"]["preferred_area"] == 1.0
        assert state["instruction"] == "Stay on firm dirt trail"
        assert "get_surface_semantics" in seen_instructions[0]
        assert "set_surface_preference" in seen_instructions[0]
        agent.stop()
    finally:
        surface_mod.stop()


def test_semantic_profile_wires_thin_surface_module_without_sensor_wires(
    allow_unbuilt_process_artifacts,
) -> None:
    std_plan = compile_profile_run_plan("standard", "real", robot="unitree/go2")
    cam_plan = compile_profile_run_plan("camera", "real", robot="unitree/go2")
    assert "SurfaceSemanticsModule" not in std_plan.modules
    assert "SurfaceSemanticsModule" not in cam_plan.modules

    plan = compile_profile_run_plan("semantic", "real", robot="unitree/go2")
    assert "SurfaceSemanticsModule" in plan.modules
    assert plan.host_config["enable_surface_semantics"] is True
    surface_proc = plan.process("surface")
    assert surface_proc.required is False
    assert surface_proc.target == "lt-surface.service"
    assert "scripts/build/build_surfaced.sh" in product_native_build_scripts(
        "nav",
        product_variant="semantic",
    )

    builder = host_builder_from_run_plan(plan)
    assert "SurfaceSemanticsModule" in builder.module_names
    specs = full_stack_wire_specs(
        builder.module_names,
        driver_module="",
        slam_profile=str(plan.host_config.get("slam_profile", "native_dds")),
        enable_semantic=True,
    )
    assert len(specs) > 0
    wires = {(spec.out_module, spec.out_port, spec.in_module, spec.in_port) for spec in specs}
    assert not any("SurfaceSemanticsModule" in w for w in wires)
