"""Tests for AgentPlannerModule - init, ports, health, and state updates."""

import builtins
import time

import pytest

from decision.modules.agent_planner import AgentPlannerModule
from runtime.module import Module, skill
from runtime.msgs.geometry import Pose, PoseStamped, Vector3
from runtime.msgs.nav import (
    NavigationGoalState,
    NavigationGoalStatus,
    NavigationLifecycle,
    NavigationState,
)
from runtime.msgs.semantic import Detection3D, SceneGraph
from runtime.stream import In, Out

# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def _make_module(**kw) -> AgentPlannerModule:
    mod = AgentPlannerModule(**kw)
    mod.setup()
    return mod


def _make_pose(x=0.0, y=0.0):
    return PoseStamped(Pose(Vector3(x, y, 0.0)), frame_id="map", ts=time.time())


def _make_scene_graph(labels=("chair", "door")):
    objs = [Detection3D(id=str(i), label=lbl, position=Vector3(float(i), 0.0, 0.0)) for i, lbl in enumerate(labels)]
    return SceneGraph(objects=objs, regions=[])


# ---------------------------------------------------------------------------
# 1. Init / port declarations
# ---------------------------------------------------------------------------


class TestAgentPlannerInit:
    def test_layer(self):
        assert AgentPlannerModule._layer == 4

    def test_in_ports(self):
        mod = AgentPlannerModule()
        assert isinstance(mod.agent_instruction, In)
        assert isinstance(mod.scene_graph, In)
        assert isinstance(mod.robot_pose, In)
        assert isinstance(mod.navigation_state, In)
        assert isinstance(mod.navigation_goal_status, In)
        assert isinstance(mod.mission_status, In)

    def test_out_ports(self):
        mod = AgentPlannerModule()
        assert isinstance(mod.agent_message, Out)
        assert isinstance(mod.planner_status, Out)
        assert "goal_pose" not in mod.ports_out
        assert "servo_target" not in mod.ports_out

    def test_default_params(self):
        mod = AgentPlannerModule()
        assert mod._llm_backend == "kimi"
        assert mod._max_steps == 10
        assert mod._timeout == 120.0

    def test_custom_params(self):
        mod = AgentPlannerModule(
            llm_backend="mock",
            max_steps=5,
            timeout=60.0,
        )
        assert mod._llm_backend == "mock"
        assert mod._max_steps == 5
        assert mod._timeout == 60.0

    def test_agent_llm_client_receives_resolved_provider_config(self, monkeypatch):
        captured = {}

        class FakeClient:
            pass

        def fake_create(config):
            captured.update(config.__dict__)
            return FakeClient()

        import decision.llm.client as llm_client
        monkeypatch.setattr(llm_client, "create_llm_client", fake_create)
        mod = AgentPlannerModule(
            llm_backend="kimi",
            llm_model="kimi-k2.5",
            llm_base_url="https://example.invalid/v1",
            llm_api_key_env="TEST_LLM_KEY",
            llm_timeout_sec=7.5,
            timeout=120.0,
        )
        mod._init_llm()
        assert captured["backend"] == "kimi"
        assert captured["model"] == "kimi-k2.5"
        assert captured["base_url"] == "https://example.invalid/v1"
        assert captured["api_key_env"] == "TEST_LLM_KEY"
        assert captured["timeout_sec"] == 7.5
        assert mod._timeout == 120.0

    def test_setup_does_not_crash(self):
        mod = _make_module(llm_backend="mock")
        mod.stop()

    def test_llm_init_attempted_on_setup(self):
        mod = _make_module(llm_backend="mock")
        assert mod._llm_init_attempted is True
        mod.stop()


# ---------------------------------------------------------------------------
# 2. State updates
# ---------------------------------------------------------------------------


class TestAgentPlannerStateUpdate:
    def setup_method(self):
        self.mod = _make_module(llm_backend="mock")

    def teardown_method(self):
        self.mod.stop()

    def test_map_pose_cached(self):
        self.mod._on_robot_pose(_make_pose(3.0, 4.0))
        pos = self.mod._robot_pos
        assert abs(float(pos[0]) - 3.0) < 1e-6
        assert abs(float(pos[1]) - 4.0) < 1e-6

    def test_scene_graph_cached(self):
        sg = _make_scene_graph()
        self.mod._on_scene_graph(sg)
        assert self.mod._latest_sg is not None
        assert self.mod._current_scene_graph is not None

    def test_mission_status_caches_nav_state(self):
        self.mod._on_mission_status({"state": "NAVIGATING"})
        assert self.mod._last_nav_state == "NAVIGATING"

    def test_mission_status_retains_recovering_without_native_source(self):
        self.mod._on_mission_status({"state": "NAVIGATING"})
        self.mod._on_mission_status({"state": "RECOVERING"})
        assert self.mod._last_nav_state == "RECOVERING"

    def test_native_navigation_state_is_authoritative(self):
        self.mod._on_mission_status({"state": "EXECUTING"})
        self.mod._on_navigation_state(
            NavigationState(
                ts=42.0,
                frame_id="map",
                boot_id="navd-boot",
                sequence=1,
                lifecycle_state=int(NavigationLifecycle.PLANNING),
            )
        )

        assert self.mod._last_nav_state == "PLANNING"

    def test_native_goal_status_is_retained_by_request(self):
        self.mod._on_navigation_goal_status(
            NavigationGoalStatus(
                ts=43.0,
                frame_id="map",
                boot_id="navd-boot",
                sequence=2,
                task_id="navigation-task-agent-goal-1",
                request_id="agent-goal-1",
                state=int(NavigationGoalState.REACHED),
                goal_epoch=1,
            )
        )

        status = self.mod._navigation_goal_status_by_request["agent-goal-1"]
        assert status["state_name"] == "REACHED"
        assert status["terminal"] is True


# ---------------------------------------------------------------------------
# 3. Health
# ---------------------------------------------------------------------------


class TestAgentPlannerHealth:
    def test_health_contains_agent_planner_key(self):
        mod = _make_module(llm_backend="mock")
        try:
            h = mod.health()
            assert isinstance(h, dict)
            assert "agent_planner" in h
            info = h["agent_planner"]
            assert "llm_backend" in info
            assert "llm_ready" in info
            assert "tools" in info
            assert "agent_runs" in info
        finally:
            mod.stop()

    def test_health_reports_llm_backend(self):
        mod = _make_module(llm_backend="mock")
        try:
            h = mod.health()
            assert h["agent_planner"]["llm_backend"] == "mock"
        finally:
            mod.stop()

    def test_health_reports_llm_init_error_when_unavailable(self, monkeypatch):
        real_import = builtins.__import__

        def fail_llm_import(name, globals=None, locals=None, fromlist=(), level=0):
            if name == "decision.llm.client":
                raise ImportError("LLM client not available")
            return real_import(name, globals, locals, fromlist, level)

        monkeypatch.setattr(builtins, "__import__", fail_llm_import)

        mod = _make_module(llm_backend="kimi")
        try:
            h = mod.health()
            assert h["agent_planner"]["llm_ready"] is False
            assert h["agent_planner"]["llm_init_attempted"] is True
        finally:
            mod.stop()


# ---------------------------------------------------------------------------
# 4. Agent tool discovery
# ---------------------------------------------------------------------------


class _FakeSkillModule(Module):
    @skill
    def hello(self, name: str = "robot") -> str:
        """Return a greeting string."""
        return f"hello {name}"


class _UnsafeSkillModule(Module):
    @skill
    def emergency_stop(self) -> str:
        """Trigger an emergency stop."""
        return "stopped"

    @skill
    def start_inspection(self, route_id: str) -> dict:
        return {"accepted": True, "route_id": route_id}


class _MetadataSkillModule(Module):
    @skill(
        description="Read retained task state.",
        parameters={"task_id": "Task identity returned by the start call."},
        output_schema={
            "type": "object",
            "properties": {"found": {"type": "boolean"}},
            "required": ["found"],
        },
        read_only=True,
    )
    def inspect_task(self, task_id: str) -> dict:
        return {"found": bool(task_id)}


class TestAgentPlannerToolDiscovery:
    def test_on_system_modules_discovers_skills(self):
        mod = AgentPlannerModule(llm_backend="mock")
        tool_mod = _FakeSkillModule()
        unsafe_mod = _UnsafeSkillModule()
        mod.on_system_modules(
            {
                "AgentPlannerModule": mod,
                "FakeSkillModule": tool_mod,
                "UnsafeSkillModule": unsafe_mod,
            }
        )

        assert "hello" in mod._agent_tool_registry
        assert any(t["name"] == "hello" for t in mod._agent_tool_list)
        # emergency_stop and start_inspection are in the blocklist
        assert "emergency_stop" not in mod._agent_tool_registry
        assert "start_inspection" not in mod._agent_tool_registry

    def test_tool_list_schema(self):
        mod = AgentPlannerModule(llm_backend="mock")
        mod.on_system_modules(
            {
                "AgentPlannerModule": mod,
                "FakeSkillModule": _FakeSkillModule(),
            }
        )

        tool = next(t for t in mod._agent_tool_list if t["name"] == "hello")
        assert "description" in tool
        assert "inputSchema" in tool
        assert tool["inputSchema"]["type"] == "object"

    def test_empty_modules_no_crash(self):
        mod = AgentPlannerModule(llm_backend="mock")
        mod.on_system_modules({})
        assert mod._agent_tool_registry == {}
        assert mod._agent_tool_list == []

    def test_shared_discovery_preserves_metadata(self):
        mod = AgentPlannerModule(llm_backend="mock")
        mod.on_system_modules({"metadata": _MetadataSkillModule()})

        tool = next(t for t in mod._agent_tool_list if t["name"] == "inspect_task")
        assert tool["inputSchema"]["properties"]["task_id"]["description"] == (
            "Task identity returned by the start call."
        )
        assert tool["outputSchema"]["type"] == "object"
        assert tool["annotations"]["readOnlyHint"] is True

    def test_same_module_instance_alias_is_discovered_once(self):
        mod = AgentPlannerModule(llm_backend="mock")
        skill_module = _FakeSkillModule()
        mod.on_system_modules({"skill.primary": skill_module, "skill.alias": skill_module})

        assert [t["name"] for t in mod._agent_tool_list].count("hello") == 1

    def test_distinct_skill_owners_are_not_silently_overwritten(self):
        mod = AgentPlannerModule(llm_backend="mock")
        with pytest.raises(ValueError, match="duplicate skill 'hello'"):
            mod.on_system_modules({"skill.a": _FakeSkillModule(), "skill.b": _FakeSkillModule()})


# BackendManager resolves TopologySemGraph from SemanticMapperModule._tsg without warning spam.
def test_backend_manager_resolves_topo_from_mapper(caplog):
    import logging
    from types import SimpleNamespace

    from decision.backends import BackendManager

    sentinel_tsg = object()
    with caplog.at_level(logging.WARNING, logger="decision.backends"):
        mgr = BackendManager(
            {
                "VectorMemoryModule": object(),
                "TaggedLocationsModule": object(),
                "SemanticMapperModule": SimpleNamespace(_tsg=sentinel_tsg),
                "LLMModule": object(),
            }
        )
    assert mgr.topo_graph is sentinel_tsg
    assert mgr.has_topo_graph is True
    assert not caplog.records

    # Missing TopologySemGraph degrades quietly at debug level instead of warning twice on boot.
    caplog.clear()
    with caplog.at_level(logging.WARNING, logger="decision.backends"):
        mgr_missing = BackendManager(
            {
                "VectorMemoryModule": object(),
                "TaggedLocationsModule": object(),
                "SemanticMapperModule": SimpleNamespace(_tsg=None),
                "LLMModule": object(),
            }
        )
    assert mgr_missing.has_topo_graph is False
    assert not caplog.records
