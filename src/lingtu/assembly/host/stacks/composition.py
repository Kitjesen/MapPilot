"""Composition helpers for product-scale module stacks."""

from __future__ import annotations

from typing import Any

from lingtu.assembly.config.endpoint_bindings import (
    endpoint_contract_for_config,
    localization_adapter_for_config,
)
from lingtu.run_plan import RunPlan
from runtime.host import HostBuilder, autoconnect

from .conversation import conversation
from .driver import driver
from .exploration import exploration
from .gateway import gateway
from .lidar import lidar
from .localization import slam
from .measurements import measurements
from .memory import DEFAULT_SEMANTIC_DIR, memory
from .native_commands import services
from .navigation import navigation
from .perception import camera as camera_stack
from .perception import perception
from .perception import surface_semantics as surface_semantics_stack
from .semantic_tasks import planner as planner_stack
from .settings import (
    driver_stack_config,
    exploration_stack_config,
    needs_lidar_for_slam,
    perception_stack_config,
)


def compose_full_stack_modules(
    *,
    robot: str,
    driver_module: str,
    slam_profile: str,
    detector: str,
    llm: str,
    gateway_port: int,
    enable_semantic: bool = True,
    enable_gateway: bool = True,
    enable_teleop: bool = True,
    enable_navigation: bool = True,
    semantic_save_dir: str = DEFAULT_SEMANTIC_DIR,
    product: str | None = None,
    required_topics: tuple[str, ...] = (),
    required_capabilities: tuple[str, ...] = (),
    run_plan: RunPlan | None = None,
    config: dict[str, Any] | None = None,
) -> HostBuilder:
    """Compose the standard LingTu/Thunder module graph before explicit wires.

    This helper is side-effect free. It constructs only the Python Host graph;
    ProductControl owns field process lifecycle through its internal
    SystemdRunner.
    """

    config = dict(config or {})
    enable_robot_driver = bool(config.get("enable_robot_driver", True))
    driver_config = driver_stack_config(
        config,
        slam_profile=slam_profile,
        driver_module=driver_module,
        enable_semantic=enable_semantic,
    )
    perception_config = perception_stack_config(config, driver_module=driver_module)
    exploration_config = exploration_stack_config(config)
    enable_lidar = _optional_bool(config.get("enable_lidar"))
    if enable_lidar is None:
        enable_lidar = needs_lidar_for_slam(slam_profile)
    lidar_backend = str(
        config.get(
            "lidar_backend",
            "mujoco" if driver_module == "MujocoDriverModule" else "mid360",
        )
    )
    services_config = dict(config)
    enable_goals = bool(services_config.pop("enable_goals", True))
    enable_semantic_planning = bool(
        config.get("enable_semantic_planning", enable_semantic)
    )
    return autoconnect(
        *_sensor_stacks(
            robot=robot,
            driver_module=driver_module,
            slam_profile=slam_profile,
            detector=detector,
            driver_config=driver_config,
            perception_config=perception_config,
            enable_robot_driver=enable_robot_driver,
            enable_lidar=enable_lidar,
            lidar_backend=lidar_backend,
            enable_semantic=enable_semantic,
            config=config,
        ),
        *_semantic_stacks(
            llm=llm,
            semantic_save_dir=semantic_save_dir,
            enable_semantic=enable_semantic,
            enable_semantic_planning=enable_semantic_planning,
            config=config,
        ),
        *_control_stacks(
            run_plan=run_plan,
            enable_goals=enable_goals,
            enable_navigation=enable_navigation,
            enable_gateway=enable_gateway,
            enable_teleop=enable_teleop,
            gateway_port=gateway_port,
            perception_config=perception_config,
            services_config=services_config,
            exploration_config=exploration_config,
            required_topics=required_topics,
            required_capabilities=required_capabilities,
            product=product,
            config=config,
        ),
    )


def _sensor_stacks(
    *,
    robot: str,
    driver_module: str,
    slam_profile: str,
    detector: str,
    driver_config: dict[str, Any],
    perception_config: dict[str, Any],
    enable_robot_driver: bool,
    enable_lidar: bool,
    lidar_backend: str,
    enable_semantic: bool,
    config: dict[str, Any],
) -> tuple[HostBuilder, ...]:
    stacks: list[HostBuilder] = []
    if enable_robot_driver:
        stacks.append(driver(robot, **driver_config))
    stacks.append(lidar(ip=config.get("lidar_ip"), enabled=enable_lidar, backend=lidar_backend))
    stacks.append(
        slam(
            slam_profile,
            localization_adapter=localization_adapter_for_config(config) or None,
            endpoint_contract=endpoint_contract_for_config(config) or None,
        )
    )
    if enable_semantic:
        stacks.append(perception(detector, **perception_config))
    elif bool(perception_config.get("enable_camera", False)):
        stacks.append(camera_stack(**perception_config))
    if bool(config.get("enable_surface_semantics", False)):
        stacks.append(surface_semantics_stack(**config))
    stacks.append(measurements(**config))
    return tuple(stacks)


def _semantic_stacks(
    *,
    llm: str,
    semantic_save_dir: str,
    enable_semantic: bool,
    enable_semantic_planning: bool,
    config: dict[str, Any],
) -> tuple[HostBuilder, ...]:
    stacks: list[HostBuilder] = []
    if enable_semantic_planning:
        stacks.append(memory(semantic_save_dir))
    if config.get("enable_conversation") and not (enable_semantic and enable_semantic_planning):
        stacks.append(conversation(**{**config, "llm": llm}))
    if enable_semantic:
        stacks.append(
            planner_stack(
                llm,
                semantic_save_dir,
                llm_model=str(config.get("llm_model", "")),
                llm_base_url=str(config.get("llm_base_url", "")),
                llm_api_key_env=str(config.get("llm_api_key_env", "")),
                llm_timeout_sec=float(config.get("llm_timeout_sec", 10.0)),
                vision_service_url=str(config.get("vision_service_url", "")),
                person_text_model_path=str(config.get("person_text_model_path", "")),
                person_text_device=str(config.get("person_text_device", "auto")),
                person_appearance_model=str(config.get("person_appearance_model", "")),
                person_appearance_device=str(config.get("person_appearance_device", "auto")),
                person_appearance_cpu_threads=int(
                    config.get("person_appearance_cpu_threads", 4)
                ),
                person_appearance_min_similarity=float(
                    config.get("person_appearance_min_similarity", 0.65)
                ),
                person_appearance_margin=float(config.get("person_appearance_margin", 0.03)),
                enable_semantic_planning=enable_semantic_planning,
            )
        )
    return tuple(stacks)


def _control_stacks(
    *,
    run_plan: RunPlan | None,
    enable_goals: bool,
    enable_navigation: bool,
    enable_gateway: bool,
    enable_teleop: bool,
    gateway_port: int,
    perception_config: dict[str, Any],
    services_config: dict[str, Any],
    exploration_config: dict[str, Any],
    required_topics: tuple[str, ...],
    required_capabilities: tuple[str, ...],
    product: str | None,
    config: dict[str, Any],
) -> tuple[HostBuilder, ...]:
    stacks: list[HostBuilder] = [
        services(
            env=run_plan.env if run_plan is not None else "real",
            enable_goals=enable_goals,
            required_topics=required_topics,
            required_capabilities=required_capabilities,
            **services_config,
        )
    ]
    if enable_navigation:
        stacks.append(navigation())
    stacks.append(exploration(**exploration_config))
    if enable_gateway:
        stacks.append(
            gateway(
                gateway_port,
                mcp_port=config.get("mcp_port", 8090),
                enable_teleop=enable_teleop,
                enable_camera=bool(perception_config.get("enable_camera", False)),
                command_output_mode=config.get("command_output_mode"),
                hardware_control_boundary=config.get("hardware_control_boundary"),
                product=product,
                run_plan=run_plan,
                measurement_sensor_ids=config.get("measurement_sensor_ids") if config.get("enable_measurements") else None,
            )
        )
    return tuple(stacks)


def _optional_bool(value: Any) -> bool | None:
    if value is None:
        return None
    if isinstance(value, str):
        return value.strip().lower() not in {"0", "false", "no", "off", ""}
    return bool(value)
