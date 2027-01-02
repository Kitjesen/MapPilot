from __future__ import annotations

import pytest

from lingtu.assembly.compile_plan import (
    compile_run_plan,
    host_builder_from_run_plan,
)
from lingtu.assembly.config.product import resolve_product_host_config
from lingtu.assembly.graph.processes import ProcessArtifact
from lingtu.assembly.host.build import host_builder
from lingtu.assembly.host.plugin_catalog import install_builtin_plugin_catalog
from perception.backends import DinoEncoderProvider

install_builtin_plugin_catalog()


@pytest.mark.parametrize(("env", "port"), [("real", 5050), ("sim", 5050)])
def test_gateway_port_reaches_host(env, port, allow_unbuilt_process_artifacts) -> None:
    plan = compile_run_plan("map", env, robot="unitree/go2" if env == "real" else "doso/thunder_v4")
    builder = host_builder_from_run_plan(plan)
    gateway = next(entry for entry in builder._entries if entry.alias == "GatewayModule")
    assert plan.host_config["gateway_port"] == port
    assert gateway.config["port"] == port


def test_direct_host_builder_defaults_to_stub_driver() -> None:
    builder = host_builder(
        slam_profile="none",
        enable_semantic=False,
        enable_gateway=False,
        enable_navigation=False,
        run_startup_checks=False,
    )

    assert "StubDogModule" in builder.export_graph().module_names


@pytest.mark.parametrize("product", ("nav",))
def test_product_model_config_reaches_all_semantic_clients(product: str) -> None:
    config = resolve_product_host_config(
        product, "real", robot="unitree/go2",
        product_variant="semantic",
    )
    config.update(
        llm="qwen",
        llm_model="selected-model",
        llm_base_url="https://example.invalid/v1",
        llm_api_key_env="TEST_LLM_KEY",
        llm_timeout_sec=7.5,
    )
    builder = host_builder(config, product=product)
    entries = {item.alias: item for item in builder._entries}

    for alias in ("SemanticPlannerModule", "AgentPlannerModule"):
        assert {key: entries[alias].config[key] for key in (
            "llm_backend", "llm_model", "llm_base_url", "llm_api_key_env", "llm_timeout_sec",
        )} == {
            "llm_backend": "qwen",
            "llm_model": "selected-model",
            "llm_base_url": "https://example.invalid/v1",
            "llm_api_key_env": "TEST_LLM_KEY",
            "llm_timeout_sec": 7.5,
        }
    assert entries["LLMModule"].config == {
        "backend": "qwen",
        "model": "selected-model",
        "base_url": "https://example.invalid/v1",
        "api_key_env": "TEST_LLM_KEY",
        "timeout_sec": 7.5,
    }


def test_host_vision_service_reaches_detector() -> None:
    builder = host_builder(
        slam_profile="none", enable_gateway=False, enable_navigation=False,
        run_startup_checks=False, detector="remote",
        vision_service_url="http://127.0.0.1:8000",
    )
    entries = {item.alias: item for item in builder._entries}
    assert entries["PerceptionModule"].config["detector"].server_url == "http://127.0.0.1:8000"


def test_dino_provider_passes_explicit_cpu_threads(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    created = {}

    class FakeDinoEncoder:
        def __init__(self, **config: object) -> None:
            created.update(config)

    monkeypatch.setattr("perception.encoding.dino.DinoEncoder", FakeDinoEncoder)

    DinoEncoderProvider.create(
        model_path="models/dinov3.onnx",
        device="cpu",
        cpu_threads=8,
    )

    assert created == {
        "model_path": "models/dinov3.onnx",
        "device": "cpu",
        "cpu_threads": 8,
    }


def test_tracking_only_requests_people_without_changing_other_product_vocabularies() -> None:
    standard = resolve_product_host_config("nav", "real", robot="unitree/go2")
    semantic = resolve_product_host_config(
        "nav", "real", robot="unitree/go2", product_variant="semantic"
    )
    assert "default_classes" not in standard
    assert "person" in semantic["default_classes"]


@pytest.mark.parametrize("product", ("teleop", "map", "nav"))
def test_real_product_host_builds_without_python_robot_driver(product: str) -> None:
    config = resolve_product_host_config(product, "real", robot="unitree/go2")
    assert config["enable_robot_driver"] is False
    assert "enable_map_modules" not in config
    builder = host_builder(config, product=product)
    assert "ThunderDriver" not in builder.export_graph().module_names


def test_inspection_product_only_loads_declared_semantic_planning_modules() -> None:
    config = resolve_product_host_config(
        "nav", "real", robot="unitree/go2", product_variant="semantic"
    )
    builder = host_builder(config, product="nav")
    names = builder.export_graph().module_names

    assert "SemanticPlannerModule" in names
    assert "LLMModule" in names
    assert "AgentPlannerModule" in names
    assert "VisualServoModule" not in names
    wires = {
        f"{wire.out_module}.{wire.out_port}->{wire.in_module}.{wire.in_port}"
        for wire in builder.export_graph().explicit_wires
    }
    assert {
        "host.bus.navigation_goal_status->nav.goals.navigation_goal_status",
        "host.bus.inspection_task_event->AgentPlannerModule.inspection_task_event",
        "SemanticPlannerModule.nav_command->nav.goals.goal_command",
        "nav.goals.goal_status->SemanticPlannerModule.goal_status",
        "nav.goals.task_status->SemanticPlannerModule.navigation_goal_status",
        "PerceptionModule.observation->SemanticPlannerModule.observation",
        "PerceptionModule.robot_pose->AgentPlannerModule.robot_pose",
        "PerceptionModule.observation_image->AgentPlannerModule.observation_image",
        "PerceptionModule.observation->VectorMemoryModule.observation",
        "host.bus.navigation_state->VectorMemoryModule.navigation_state",
    } <= wires
    assert not any(wire.endswith("->SemanticPlannerModule.odometry") for wire in wires)
    assert not any(wire.startswith("AgentPlannerModule.goal_pose->") for wire in wires)
    assert not any(wire.startswith("AgentPlannerModule.servo_target->") for wire in wires)


@pytest.mark.parametrize(
    ("env", "robot", "env_config"),
    (
        ("real", "unitree/go2", None),
        ("sim", "doso/thunder_v4", {"backend": "mujoco"}),
    ),
)
def test_tracking_product_builds_person_following_and_conversation(
    env: str,
    robot: str | None,
    env_config: dict[str, str] | None,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(
        ProcessArtifact,
        "from_repository_path",
        classmethod(lambda cls, root, path: cls(str(path))),
    )
    plan = compile_run_plan(
        "nav",
        env,
        robot=robot,
        product_variant="semantic",
        env_config=env_config,
    )
    host_builder = host_builder_from_run_plan(plan)
    graph = host_builder.export_graph()
    names = set(graph.module_names)
    wires = {
        f"{wire.out_module}.{wire.out_port}->{wire.in_module}.{wire.in_port}"
        for wire in graph.explicit_wires
    }

    assert plan.has_process("camera")
    assert {
        "camera",
        "PerceptionModule",
        "SemanticPlannerModule",
        "AgentPlannerModule",
        "GatewayModule",
        "host.bus",
        "nav.commands",
        "nav.goals",
    } <= names
    assert "VisualServoModule" not in names
    assert "LLMModule" in names
    llm_entries = [entry for entry in host_builder._entries if entry.alias == "LLMModule"]
    assert len(llm_entries) == 1
    assert llm_entries[0].config == {
        "backend": "kimi",
        "model": "kimi-k3.1-pro",
        "base_url": "https://api.moonshot.cn/v1",
        "api_key_env": "MOONSHOT_API_KEY",
        "timeout_sec": 30.0,
    }
    assert {
        "camera.color_image->PerceptionModule.color_image",
        "camera.depth_image->PerceptionModule.depth_image",
        "camera.camera_info->PerceptionModule.camera_info",
        "PerceptionModule.observation->SemanticPlannerModule.observation",
        "PerceptionModule.scene_graph->GatewayModule.scene_graph",
        "AgentPlannerModule.agent_message->GatewayModule.agent_message",
    } <= wires
