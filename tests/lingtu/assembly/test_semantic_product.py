from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from lingtu.assembly.compile_plan import (
    compile_profile_run_plan,
    compile_run_plan,
    host_builder_from_run_plan,
)
from lingtu.assembly.host.stacks.calibration_check import run_calibration_check
from runtime.config import load_config


def test_real_nav_semantic_variant_compiles_the_existing_semantic_stack() -> None:
    standard = compile_run_plan("nav", "real", robot="unitree/go2")
    plan = compile_run_plan(
        "nav",
        "real",
        robot="unitree/go2",
        product_variant="semantic",
    )
    builder = host_builder_from_run_plan(plan)

    assert plan.product_variant == "semantic"
    assert plan.native_nav == standard.native_nav
    assert {process.name for process in plan.processes} == {
        "lidar",
        "slam",
        "maps",
        "nav",
        "driver",
        "camera",
        "video",
        "host",
    }
    assert plan.process("video").required is False
    assert {
        "/camera/color/image_raw",
        "/camera/depth/image_raw",
        "/camera/color/camera_info",
        "/nav/semantic/views/request",
        "/nav/semantic/views/result",
    } <= set(plan.required_topics)
    assert {
        "PerceptionModule",
        "LLMModule",
        "SemanticPlannerModule",
        "AgentPlannerModule",
        "VisualServoModule",
    } <= set(builder.module_names)
    assert builder.module_names == plan.modules
    assert builder.required_module_names == plan.critical_modules


def test_semantic_variant_resolves_explicit_model_and_detector_contract() -> None:
    plan = compile_run_plan(
        "nav",
        "real",
        robot="unitree/go2",
        product_variant="semantic",
    )

    assert plan.host_config["detector"] == "yolo_world"
    assert plan.host_config["default_classes"] == "person . bottle . cup . glass wall . glass door . window"
    assert plan.host_config["llm"] == "kimi"
    assert plan.host_config["llm_model"] == "kimi-k3.1-pro"
    assert plan.host_config["llm_base_url"] == "https://api.moonshot.cn/v1"
    assert plan.host_config["llm_api_key_env"] == "MOONSHOT_API_KEY"
    assert plan.host_config["llm_timeout_sec"] == 30.0
    assert plan.host_config["enable_semantic"] is True
    assert plan.host_config["enable_semantic_planning"] is True
    assert plan.host_config["run_startup_checks"] is True


def test_semantic_variant_keeps_robot_selection_and_calibration_boundary() -> None:
    go2 = compile_run_plan(
        "nav",
        "real",
        robot="unitree/go2",
        product_variant="semantic",
    )
    thunder = compile_run_plan(
        "nav",
        "real",
        robot="doso/thunder_v4",
        product_variant="semantic",
    )
    go2_config = yaml.safe_load(
        Path("config/robots/unitree/go2/robot.yaml").read_text(encoding="utf-8")
    )

    assert go2.robot == "unitree/go2"
    assert thunder.robot == "doso/thunder_v4"
    assert go2.host_config["driver_backend"] == "go2"
    assert thunder.host_config["driver_backend"] == "doso"
    assert go2.host_config["detector"] == thunder.host_config["detector"] == "yolo_world"
    assert go2_config["calibration"]["camera"]["status"] == "verified"
    preflight = run_calibration_check(
        config=load_config("config/robots/unitree/go2/robot.yaml"),
        require_camera=True,
        require_slam=True,
    )
    assert preflight.ok is True
    assert any("Camera calibration is marked verified" in info for info in preflight.info)


def test_existing_nav_variants_and_sim_support_remain_unchanged(allow_unbuilt_process_artifacts) -> None:
    default = compile_run_plan("nav", "real", robot="unitree/go2")
    standard = compile_run_plan(
        "nav",
        "real",
        robot="unitree/go2",
        product_variant="standard",
    )
    camera = compile_run_plan(
        "nav",
        "real",
        robot="unitree/go2",
        product_variant="camera",
    )

    assert default == standard
    assert default.product_variant == "standard"
    assert default.host_config["detector"] == "bpu"
    assert camera.host_config["detector"] == "bpu"
    assert "SemanticPlannerModule" not in default.modules
    assert "SemanticPlannerModule" not in camera.modules
    with pytest.raises(ValueError, match="does not support Product 'nav' variant 'camera'"):
        compile_run_plan(
            "nav",
            "sim",
            robot="doso/thunder_v4",
            product_variant="camera",
            env_config={"backend": "mujoco"},
        )
    sim_semantic = compile_run_plan(
        "nav",
        "sim",
        robot="doso/thunder_v4",
        product_variant="semantic",
        env_config={"backend": "mujoco"},
    )
    assert sim_semantic.product_variant == "semantic"
    assert sim_semantic.has_process("camera")
    assert not sim_semantic.has_process("video")
    assert {"PerceptionModule", "VisualServoModule", "InspectionEvidenceModule"} <= set(sim_semantic.modules)


@pytest.mark.parametrize(
    "compiler_kind,env,robot",
    [
        ("product", "real", "unitree/go2"),
        ("profile", "sim", "doso/thunder_v4"),
    ],
)
def test_semantic_wires_visual_search_config(
    compiler_kind,
    env,
    robot,
    allow_unbuilt_process_artifacts,
):
    env_cfg = {"backend": "mujoco"} if env == "sim" else None
    if compiler_kind == "product":
        plan = compile_run_plan("nav", env, robot=robot, product_variant="semantic", env_config=env_cfg)
    else:
        plan = compile_profile_run_plan("semantic", env, robot=robot, env_config=env_cfg)

    builder = host_builder_from_run_plan(plan)
    planner = next(entry for entry in builder._entries if entry.name == "SemanticPlannerModule")
    agent = next(entry for entry in builder._entries if entry.name == "AgentPlannerModule")

    assert planner.config["visual_search"] is True
    assert planner.config["allow_live_mapless"] is True
    assert planner.config["approach_distance"] == pytest.approx(2.8)
    assert planner.config["verification_timeout_s"] == pytest.approx(60.0)
    assert planner.config["visual_search_timeout_s"] == pytest.approx(20.0)
    assert planner.config["visual_search_recheck_s"] == pytest.approx(4.5)
    assert planner.config["streaming_visual_search"] is True
    assert planner.config["visual_search_prefetch_m"] == pytest.approx(2.2)
    assert agent.config["timeout"] == pytest.approx(240.0)
    assert agent.config["scout_enabled"] is True


# Semantic planner enables ScoutNav by default while explicit overrides and standalone conversation remain configurable.
def test_semantic_wires_scout_enabled() -> None:
    from lingtu.assembly.config.product import resolve_product_host_config
    from lingtu.assembly.host.build import host_builder
    from lingtu.assembly.host.stacks.conversation import conversation

    default_cfg = resolve_product_host_config(
        "nav",
        "real",
        robot="unitree/go2",
        product_variant="semantic",
    )
    default_agent = next(
        entry for entry in host_builder(default_cfg, product="nav")._entries
        if entry.name == "AgentPlannerModule"
    )
    assert default_agent.config["scout_enabled"] is True

    overridden_cfg = resolve_product_host_config(
        "nav",
        "real",
        robot="unitree/go2",
        product_variant="semantic",
        overrides={"scout_enabled": False},
    )
    agent = next(
        entry for entry in host_builder(overridden_cfg, product="nav")._entries
        if entry.name == "AgentPlannerModule"
    )
    assert agent.config["scout_enabled"] is False

    standalone = next(
        entry for entry in conversation("kimi")._entries
        if entry.name == "AgentPlannerModule"
    )
    assert standalone.config["scout_enabled"] is False
