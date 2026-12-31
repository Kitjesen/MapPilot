"""Compile Products into immutable RunPlans and Host builders."""

from __future__ import annotations

import copy
import math
import os
import re
from collections.abc import Mapping, Sequence
from dataclasses import replace
from pathlib import Path
from typing import Any

from lingtu.assembly.config.camera import camera_environment
from lingtu.assembly.config.endpoint_bindings import (
    endpoint_transport_for_config,
)
from lingtu.assembly.config.explore import explore_environment
from lingtu.assembly.config.lidar import lidar_environment
from lingtu.assembly.config.maps import mapd_environment
from lingtu.assembly.config.native_navigation import (
    NATIVE_NAV_ENVIRONMENT,
    compile_native_nav_config,
)
from lingtu.assembly.config.native_parameters import resolve_parameters
from lingtu.assembly.config.product import (
    EnvSpec,
    resolve_env_spec,
    resolve_product_host_runtime,
)
from lingtu.assembly.config.simulation import compile_simulation_snapshot
from lingtu.assembly.config.slam import slam_environment
from lingtu.assembly.graph import (
    ProcessSpec,
    load_runtime_graph,
    resolve_processes,
    resolve_stop_before_start,
    valid_process_name,
)
from lingtu.assembly.graph.loader import (
    PRODUCT_HOST_CAPABILITIES,
    RuntimeGraph,
    product_requirements,
    resolve_product_variant_spec,
)
from lingtu.assembly.graph.settings import load_settings
from lingtu.assembly.host.build import host_builder
from lingtu.assembly.profiles import load_mode, load_profile
from lingtu.products import ProductLifecycle, product_name
from lingtu.run_plan import RunPlan
from runtime.host import HostBuilder

_SIM_TRUTH_SLAM_CONFIG = "config/system/settings/sim_mid360.yaml"
_SIM_LTLIO_SLAM_CONFIG = "config/system/settings/sim_mid360_slam.yaml"


def compile_profile_run_plan(
    profile: str,
    env: str,
    *,
    robot: str | None = None,
    env_config: Mapping[str, Any] | None = None,
    overrides: Mapping[str, Any] | None = None,
    parameter_overrides: Mapping[str, Any] | None = None,
    graph: RuntimeGraph | None = None,
) -> RunPlan:
    """Compile the persistent startup stack for one hardware Profile in default mode."""

    graph = graph or load_runtime_graph()
    env_name = _env_name(env)
    profile_spec = load_profile(profile)
    mode_spec = load_mode(profile_spec.default_mode)
    env_spec = resolve_env_spec(env_name, robot=robot, env_config=env_config, graph=graph)
    provided_roles = set(env_spec.implementation.get("provided_roles") or ())

    # Start from the nav Product variant so all hardware/camera/semantic/global/local
    # settings stay in one place, then overlay the Profile processes and default mode.
    spec = copy.deepcopy(
        resolve_product_variant_spec(
            "nav",
            graph.products["nav"],
            product_variant=profile_spec.name,
        )
    )
    explore_settings: dict[str, Any] = {"includes": ["explore"]}
    load_settings(explore_settings, graph.root / "settings")
    spec["explore"] = explore_settings["explore"]

    processes = [role for role in profile_spec.processes if role in provided_roles]
    optional = [role for role in profile_spec.optional_processes if role in processes]
    spec["name"] = mode_spec.name
    spec["product_variant"] = profile_spec.name
    spec["session_mode"] = mode_spec.session_mode
    spec["native_control_mode"] = mode_spec.nav_control_mode
    spec["slam_mode"] = mode_spec.slam_mode
    spec["requires_map"] = mode_spec.requires_map
    spec["switch_policy"] = "online"
    spec["online_hot_switch_supported"] = True
    spec["processes"] = processes
    if optional:
        spec["optional_processes"] = optional
    else:
        spec.pop("optional_processes", None)

    topics = list(dict.fromkeys([*(spec.get("topics") or ()), *profile_spec.topics, "/nav/traversability"]))
    spec["topics"] = topics
    spec["capabilities"] = list(
        dict.fromkeys(
            [
                *(spec.get("capabilities") or ()),
                *(cap for cap in profile_spec.capabilities if cap not in PRODUCT_HOST_CAPABILITIES),
            ]
        )
    )
    host_cfg = dict(spec.get("host") or {})
    host_caps = list(
        dict.fromkeys(
            [
                *(cap for cap in profile_spec.capabilities if cap in PRODUCT_HOST_CAPABILITIES),
                "exploration_adapter",
            ]
        )
    )
    host_cfg["capabilities"] = host_caps
    if env_name == "real" and "semantic" in host_caps and env_spec.robot_config is not None:
        env_detector = str(os.environ.get("LINGTU_PERCEPTION_DETECTOR") or "").strip()
        robot_detector = str(env_spec.robot_config.perception.detector.backend or "").strip()
        if env_detector:
            host_cfg["detector"] = env_detector
        elif robot_detector:
            host_cfg["detector"] = robot_detector
    spec["host"] = host_cfg

    native_nav = dict(spec.get("native_nav") or {})
    teleop_cfg = dict(native_nav.get("teleop") or {})
    teleop_cfg["planner"] = bool(mode_spec.teleop_local_planner)
    teleop_cfg.setdefault("takeover", True)
    native_nav["teleop"] = teleop_cfg
    # Persistent online stacks switch across teleop/teleop_avoid/map/nav without restarting navd;
    # navd only engages the velocity smoother on unassisted teleop and operator takeover.
    native_nav["smoothing"] = True
    spec["native_nav"] = native_nav

    # Persistent stack boots in teleop_avoid (odometry), where mapd.live is False until
    # the operator switches to map/nav/explore. Keep MapScene streaming enabled without
    # blocking startup readiness on an active map.
    merged_overrides = {
        "require_map_scene": False,
        "enable_map_scene": True,
        **dict(overrides or {}),
    }

    return compile_run_plan(
        mode_spec.name,
        env_name,
        robot=robot,
        product_variant=profile_spec.name,
        env_config=env_config,
        overrides=merged_overrides,
        parameter_overrides=parameter_overrides,
        graph=graph,
        _product_spec_override=spec,
    )


def compile_run_plan(
    product: str,
    env: str,
    *,
    robot: str | None = None,
    product_variant: str | None = None,
    local_planner: str | None = None,
    env_config: Mapping[str, Any] | None = None,
    overrides: Mapping[str, Any] | None = None,
    parameter_overrides: Mapping[str, Any] | None = None,
    graph: RuntimeGraph | None = None,
    _product_spec_override: Mapping[str, Any] | None = None,
) -> RunPlan:
    """Compile one Product without starting Modules or native processes."""

    try:
        resolved_product = product_name(product)
    except ValueError as exc:
        raise ValueError(f"{product!r} is not a Product") from exc
    graph = graph or load_runtime_graph()
    env_name = _env_name(env)
    resolved = resolve_product_host_runtime(
        resolved_product,
        env_name,
        robot=robot,
        product_variant=product_variant,
        local_planner=local_planner,
        env_config=env_config,
        overrides=overrides,
        graph=graph,
        product_spec_override=_product_spec_override,
    )
    resolved_config = dict(resolved.config)
    product_spec = resolved.product_spec
    env_spec = resolved.env_spec
    implementation = env_spec.implementation
    process_control = str(
        implementation.get("process_control") or "module"
    ).strip()
    if (
        env_name == "real"
        and env_spec.robot_config is not None
        and env_spec.robot_config.gnss.enabled
        and "gnss" in set(implementation.get("provided_roles") or ())
    ):
        product_spec = copy.deepcopy(dict(product_spec))
        proc_list = list(product_spec.get("processes") or ())
        if "gnss" not in proc_list:
            proc_list.append("gnss")
            product_spec["processes"] = proc_list
        opt_list = list(product_spec.get("optional_processes") or ())
        if "gnss" not in opt_list:
            opt_list.append("gnss")
            product_spec["optional_processes"] = opt_list
    resolved_product_variant = resolved.product_variant
    required_topics, required_capabilities = product_requirements(resolved_product, product_spec)

    validate_route_contract_for_resolved_config(resolved_config)
    route_contract = route_contract_name_for_resolved_config(resolved_config)

    processes: tuple[ProcessSpec, ...] = ()
    available_processes: tuple[ProcessSpec, ...] = ()
    process_conflicts: tuple[str, ...] = ()
    support_processes: tuple[str, ...] = ()
    if process_control in {"systemd", "subprocess"}:
        (
            processes,
            available_processes,
            process_conflicts,
            support_processes,
        ) = resolve_processes(
            resolved_product,
            env_name,
            graph=graph,
            env_config=(
                {"backend": env_spec.config.backend}
                if env_spec.config.backend is not None
                else None
            ),
            implementation=implementation,
            product_spec=product_spec,
        )
    product_roles = _product_roles(product_spec, product=resolved_product)
    has_camera = "camera" in product_roles
    resolved_config["enable_camera"] = has_camera
    resolved_config["use_driver_camera"] = False
    if has_camera:
        resolved_config["camera_backend"] = "dds"
    else:
        resolved_config.pop("camera_backend", None)
    native_nav = product_spec.get("native_nav")
    if native_nav is None:
        native_nav = {}
    if not isinstance(native_nav, Mapping):
        raise ValueError(f"Product {resolved_product!r} native_nav must be a mapping")

    backend = env_spec.config.backend or ""
    simulation = compile_simulation_snapshot(
        env=env_name,
        process_control=process_control,
        backend=backend,
        robot=resolved.robot,
        implementation=implementation,
        repository_root=_REPO_ROOT,
        product=resolved_product,
        viewer=env_spec.config.viewer,
        session_source=env_spec.config.session,
    )
    processes, available_processes = _bind_unreal_camera(simulation, processes, available_processes)
    processes, available_processes, measurements_enabled = _bind_measurements(
        simulation, processes, available_processes, resolved_config
    )
    if env_name == "sim":
        geometry = simulation["physics_plan"]["robots"][0].get("navigation_geometry", {})
        for name in ("collision_cylinder_radius_m", "collision_cylinder_offset_m",
                     "collision_clearance_below_m", "collision_clearance_above_m"):
            if name in geometry:
                resolved_config.setdefault(name, geometry[name])
        for name in ("support_height_m", "support_height_tolerance_m", "max_slope"):
            if name in geometry:
                resolved_config.setdefault(f"octoplanner3d_{name}", geometry[name])
    if env_name == "sim" and has_camera:
        resolved_config["detector"] = "sim_scene"
        world_mjcf = simulation["physics_plan"]["world"]["mjcf"]
        resolved_config.setdefault("world", Path(world_mjcf).as_posix())
        scenario_plan = simulation.get("scenario_plan")
        if isinstance(scenario_plan, Mapping):
            resolved_config["scenario_entities"] = [
                entity
                for entity in scenario_plan.get("entities", ())
                if isinstance(entity, Mapping)
                and entity.get("entity_type") != "robot"
            ]
    # Critical Host modules are Product semantics. An Env may select concrete
    # processes, but it must not weaken the Product's startup barrier.
    critical_modules = _string_tuple(product_spec.get("critical_modules"))
    if measurements_enabled:
        critical_modules = (*critical_modules, *(name for name in ("measurements", "sensor.controls") if name not in critical_modules))
    builder = host_builder(
        resolved_config,
        product=resolved_product,
        required_topics=required_topics,
        required_capabilities=required_capabilities,
    )
    if route_contract:
        builder.route_contract(route_contract)
    if critical_modules:
        builder.require_modules(*critical_modules)
    from lingtu.assembly.config.validation import validate_product

    issues = validate_product(
        resolved_product,
        product_spec=product_spec,
        implementation=implementation,
        config=resolved_config,
        module_names=builder.module_names,
        env_name=env_name,
    )
    if issues:
        detail = "; ".join(f"{issue.code}: {issue.message}" for issue in issues)
        raise ValueError(f"Product validation failed: {detail}")

    stop_before_start = resolve_stop_before_start(
        implementation,
        available_processes,
        process_conflicts,
        owner=f"env {env_name}",
    )
    lifecycle = ProductLifecycle.from_spec(resolved_product, product_spec).as_dict()
    compiled_native_nav = compile_native_nav_config(
        resolved_product,
        {
            **resolved_config,
            "native_control_mode": lifecycle["native_control_mode"],
            "native_nav": dict(native_nav),
            "maps": product_spec.get("maps"),
        },
        settings_directory=graph.root / "settings",
    )
    physical_limits = None
    if env_spec.robot_config is not None:
        speed = env_spec.robot_config.speed
        if isinstance(speed.max_linear, bool) or isinstance(speed.max_angular, bool):
            raise ValueError("RobotConfig speed.max_linear and speed.max_angular must be finite and positive")
        physical_limits = (float(speed.max_linear), float(speed.max_angular))
        if any(not math.isfinite(value) or value <= 0.0 for value in physical_limits):
            raise ValueError("RobotConfig speed.max_linear and speed.max_angular must be finite and positive")
        compiled_native_nav = compiled_native_nav.limit_motion(*physical_limits)
    native_nav_contract = dict(compiled_native_nav.native_nav)
    del native_nav_contract["octoplanner3d"]
    del native_nav_contract["recovery"]
    del native_nav_contract["smoothing"]
    process_environment = _process_environment(
        product=resolved_product,
        settings=product_spec,
        env_spec=env_spec,
        native_environment=compiled_native_nav.environment,
        lifecycle=lifecycle,
        roles=product_roles,
        process_control=process_control,
        simulation=simulation,
    )
    product_parameters = product_spec.get("parameters", {})
    if not isinstance(product_parameters, Mapping):
        raise ValueError(f"Product {resolved_product!r} parameters must be a mapping")
    product_parameters = dict(product_parameters)
    env_parameters = _env_parameters(
        env=env_name,
        implementation=implementation,
        env_spec=graph.envs.get(env_name),
    )
    parameters = resolve_parameters(
        settings_directory=graph.root / "settings",
        env_overrides=env_parameters,
        product_parameters=product_parameters,
        session_overrides=parameter_overrides,
        map_publish_hz=_traversability_publish_hz(
            env=env_name,
            implementation=implementation,
            env_spec=graph.envs.get(env_name),
        ),
    ).as_dict()
    return RunPlan.create(
        product=resolved_product,
        product_variant=resolved_product_variant,
        env=env_name,
        robot=resolved.robot,
        process_control=process_control,
        modules=builder.module_names,
        processes=processes,
        available_processes=available_processes,
        support_processes=support_processes,
        stop_before_start=stop_before_start,
        required_topics=required_topics,
        required_capabilities=required_capabilities,
        critical_modules=critical_modules,
        native_nav=native_nav_contract,
        process_environment=process_environment,
        route_contract=route_contract,
        host_config=resolved_config,
        lifecycle=lifecycle,
        parameters=parameters,
        simulation=simulation,
    )


def _bind_unreal_camera(
    simulation: Mapping[str, Any], processes: tuple[ProcessSpec, ...], available: tuple[ProcessSpec, ...],
) -> tuple[tuple[ProcessSpec, ...], tuple[ProcessSpec, ...]]:
    """Bind the existing native camera publisher's optical frame, not a new protocol."""
    streams = simulation.get("sensor_plan", {}).get("streams", {})
    cameras = [stream for kind in ("rgb", "depth") for stream in streams.get(kind, [])]
    if not any(stream.get("source") == "unreal_camera" for stream in cameras):
        return processes, available
    if simulation["session"]["runtime"]["mode"] != "unreal" or any(
        (s.get("owner"), s.get("source"), s.get("transport")) != ("visual", "unreal_camera", "camera_shm")
        for s in cameras
    ):
        raise ValueError("UE camera source requires explicit Unreal mode and one source owner")
    frames = {s.get("frame_id") for s in cameras}
    if len(frames) != 1:
        raise ValueError("Product RGB-D endpoint requires one optical frame")
    frame = next(iter(frames))
    if not isinstance(frame, str) or not frame or frame != frame.strip() or "\0" in frame:
        raise ValueError("UE camera optical frame must be explicit")
    endpoints = [p for p in processes if "camera" in p.provides]
    if len(endpoints) != 1 or endpoints[0].manager != "direct" or endpoints[0].command is None:
        raise ValueError("UE camera requires one native camera endpoint with an optical frame")
    endpoint = endpoints[0]
    command = endpoint.command
    assert command is not None
    if Path(command.artifact.path).name not in {"lingtu_mujoco_sensor_publisher", "lingtu_mujoco_sensor_publisher.exe"}:
        raise ValueError("UE camera frame requires the native sensor publisher")
    positions = [i for i, arg in enumerate(command.argv) if arg.split("=", 1)[0] == "--camera-frame"]
    if positions:
        i = positions[0]
        if (len(positions) != 1 or command.argv[i] != "--camera-frame" or i + 1 >= len(command.argv)
                or command.argv[i + 1] != frame):
            raise ValueError("native camera frame conflicts with the SensorPlan optical frame")
    else:
        command = replace(command, argv=(*command.argv, "--camera-frame", frame))
    matches = [p for p in available if p.name == endpoint.name]
    if len(matches) != 1 or matches[0].command != endpoint.command:
        raise ValueError("native camera frame endpoint must match available_processes")
    return tuple(replace(p, command=command) if p.name == endpoint.name else p for p in processes), tuple(
        replace(p, command=command) if p.name == endpoint.name else p for p in available
    )


def _bind_measurements(
    simulation: Mapping[str, Any],
    processes: tuple[ProcessSpec, ...],
    available_processes: tuple[ProcessSpec, ...],
    config: dict[str, Any],
) -> tuple[tuple[ProcessSpec, ...], tuple[ProcessSpec, ...], bool]:
    """Bind declared measurement streams to the existing authenticated endpoint."""
    sensor_plan = simulation.get("sensor_plan", {})
    streams = sensor_plan.get("streams", {})
    kinds = [kind for kind in ("thermal", "acoustic", "semantic") if kind in streams]
    if not kinds:
        return processes, available_processes, False
    session_id = sensor_plan.get("session_id")
    if not isinstance(session_id, str) or re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,62}", session_id) is None:
        raise ValueError("measurement sensor_plan.session_id must be an explicit session ID")
    scenario = simulation.get("scenario_plan")
    if scenario is None:
        model_generation = reset_generation = 0
    else:
        if not isinstance(scenario, Mapping):
            raise ValueError("measurement scenario_plan must be a mapping")
        raw_model_generation = scenario.get("model_generation")
        raw_reset_generation = scenario.get("reset_generation")
        if (not isinstance(raw_model_generation, int) or isinstance(raw_model_generation, bool)
                or raw_model_generation < 0 or not isinstance(raw_reset_generation, int)
                or isinstance(raw_reset_generation, bool) or raw_reset_generation < 0):
            raise ValueError("measurement scenario generations must be non-negative integers")
        model_generation = raw_model_generation
        reset_generation = raw_reset_generation
    sensor_ids: list[str] = []
    measurement_sensors: dict[str, dict[str, Any]] = {}
    for kind in kinds:
        declarations = streams[kind]
        if not isinstance(declarations, list | tuple) or not declarations:
            raise ValueError(f"measurement streams.{kind} must be a nonempty list")
        for stream in declarations:
            sensor_id = stream.get("sensor_id") if isinstance(stream, Mapping) else None
            if (
                not isinstance(sensor_id, str) or not sensor_id or sensor_id != sensor_id.strip()
                or "\0" in sensor_id or sensor_id in sensor_ids
            ):
                raise ValueError("measurement streams require explicit unique sensor IDs")
            identity = {}
            for field in ("instance_id", "frame_id"):
                value = stream.get(field)
                if not isinstance(value, str) or not value or value != value.strip() or "\0" in value:
                    raise ValueError(f"measurement streams.{kind}.{field} must be an explicit source identity")
                identity[field] = value
            measurement_sensors[sensor_id] = {
                "modality": kind,
                "session_id": session_id,
                **identity,
                "model_generation": model_generation,
                "reset_generation": reset_generation,
            }
            sensor_ids.append(sensor_id)
    cameras = [process for process in processes if "camera" in process.provides]
    if len(cameras) != 1 or cameras[0].manager != "direct":
        raise ValueError("measurement streams require one selected native camera endpoint")
    camera = cameras[0]
    command = camera.command
    if command is None:
        raise ValueError("measurement streams require one selected native camera endpoint")
    if Path(command.artifact.path).name not in {
        "lingtu_mujoco_sensor_publisher", "lingtu_mujoco_sensor_publisher.exe"
    }:
        raise ValueError("measurement camera endpoint must use the native sensor publisher")
    argv = command.argv
    options = [arg.split("=", 1)[0] for arg in argv if arg.startswith("--")]
    if len(set(options)) != len(options):
        raise ValueError("measurement camera endpoint contains duplicate arguments")

    def argument(flag: str, *, takes_value: bool = False, optional: bool = False) -> str | None:
        positions = [index for index, arg in enumerate(argv) if arg == flag or arg.startswith(flag + "=")]
        if not positions and optional:
            return None
        if len(positions) != 1 or argv[positions[0]] != flag:
            raise ValueError(f"measurement camera endpoint requires exactly one {flag}")
        index = positions[0]
        if takes_value:
            if index + 1 == len(argv) or argv[index + 1].startswith("--"):
                raise ValueError(f"measurement camera endpoint requires a value for {flag}")
            return argv[index + 1]
        return None

    argument("--local-endpoint")
    argument("--dds")
    if argument("--stream", takes_value=True) != "camera":
        raise ValueError("measurement camera endpoint requires --stream camera")
    domain = argument("--domain-id", takes_value=True)
    if domain is None or not domain.isdecimal() or not 0 <= int(domain) <= 232:
        raise ValueError("measurement camera endpoint requires a DDS domain in 0..232")
    if dict(command.env).get("LINGTU_DDS_DOMAIN_ID", domain) != domain:
        raise ValueError("measurement camera endpoint DDS domain conflicts with its environment")
    forbidden = {
        "--measurement-product-session-id", "--stdin-records", "--validate-records",
        "--restamp-stdin-records", "--ready-file", "--navigation-fixture", "--sim-lidar-raw-frame",
    }
    if any(arg.split("=", 1)[0] in forbidden for arg in argv):
        raise ValueError("measurement camera endpoint has incompatible input or Product identity arguments")
    existing_session = argument("--measurement-session-id", takes_value=True, optional=True)
    if existing_session is not None and existing_session != session_id:
        raise ValueError("measurement camera endpoint session conflicts with sensor_plan.session_id")
    if existing_session is None:
        command = replace(command, argv=(*argv, "--measurement-session-id", session_id))
    available = [process for process in available_processes if process.name == camera.name]
    if len(available) != 1 or available[0].command != camera.command:
        raise ValueError("measurement camera endpoint must match available_processes")

    def bind(records: tuple[ProcessSpec, ...]) -> tuple[ProcessSpec, ...]:
        return tuple(replace(process, command=command) if process.name == camera.name else process for process in records)

    config.update(
        enable_measurements=True,
        measurement_session_id=session_id,
        measurement_sensor_ids=sensor_ids,
        measurement_sensors=measurement_sensors,
    )
    return bind(processes), bind(available_processes), True


def host_builder_from_run_plan(plan: RunPlan) -> HostBuilder:
    """Recreate only the Host graph declared by a RunPlan."""

    config = plan.host_config
    route_contract = route_contract_name_for_resolved_config(config)
    if route_contract != plan.route_contract:
        raise ValueError(
            "RunPlan Host route contract mismatch: "
            f"plan={plan.route_contract!r} config={route_contract!r}"
        )
    validate_route_contract_for_resolved_config(config)
    builder = host_builder(
        config,
        product=plan.product,
        required_topics=plan.required_topics,
        required_capabilities=plan.required_capabilities,
        run_plan=plan,
    )
    if plan.route_contract:
        builder.route_contract(plan.route_contract)
    if plan.critical_modules:
        builder.require_modules(*plan.critical_modules)
    if builder.module_names != plan.modules:
        raise ValueError(
            "RunPlan Host modules do not match the current assembly: "
            f"plan={plan.modules!r} assembly={builder.module_names!r}"
        )
    return builder


def route_contract_name_for_resolved_config(config: Mapping[str, Any]) -> str | None:
    """Return the external route contract selected by a resolved config.

    Route contracts are boundary metadata. They validate endpoint topics and
    adapter ownership, but they do not change ModulePort delivery unless a
    HostBuilder route contracts remain metadata and never select Module delivery.
    """

    endpoint_transport = endpoint_transport_for_config(config, default="").lower()
    if endpoint_transport == "dds":
        return "robot"
    return None


def validate_route_contract_for_resolved_config(config: Mapping[str, Any]) -> None:
    """Fail fast when a resolved endpoint references an invalid route contract."""

    route_contract = route_contract_name_for_resolved_config(config)
    if not route_contract:
        return

    from runtime.route_contract import load_route_contract, validate_route_contract

    contract = load_route_contract(route_contract)
    issues = validate_route_contract(contract)
    if issues:
        detail = "; ".join(f"{issue.code}:{issue.scope}: {issue.message}" for issue in issues)
        raise ValueError(f"invalid route contract '{route_contract}': {detail}")


def _env_name(value: Any) -> str:
    env = str(value or "").strip()
    if env not in {"real", "sim"}:
        raise ValueError(f"env must be 'real' or 'sim', received {env!r}")
    return env


def _quat_wxyz_to_zyx_rpy(q: Sequence[float]) -> tuple[float, float, float]:
    """Convert quaternion `[w, x, y, z]` to intrinsic ZYX Euler angles `(roll, pitch, yaw)`."""
    if len(q) != 4:
        raise ValueError("quaternion_wxyz must contain 4 elements")
    w, x, y, z = (float(v) for v in q)
    if not all(math.isfinite(v) for v in (w, x, y, z)):
        raise ValueError("quaternion_wxyz must contain finite values")
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm <= 1e-12:
        raise ValueError("quaternion_wxyz must have non-zero norm")
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    sin_pitch = max(-1.0, min(1.0, -2.0 * (x * z - w * y)))
    pitch = math.asin(sin_pitch)
    if abs(sin_pitch) < 1.0 - 1e-6:
        roll = math.atan2(2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y))
        yaw = math.atan2(2.0 * (x * y + w * z), 1.0 - 2.0 * (y * y + z * z))
    else:
        r01 = 2.0 * (x * y - w * z)
        r11 = 1.0 - 2.0 * (x * x + z * z)
        roll = math.atan2(r01, r11) if sin_pitch > 0.0 else math.atan2(-r01, r11)
        yaw = 0.0
    return roll, pitch, yaw


_GLASS_FORWARD_ENV_KEYS = (
    "LINGTU_GLASS_DEPTH_MODEL",
    "LINGTU_GLASS_MASK_MODEL",
    "LINGTU_GLASS_MASK_CLASS_IDS",
    "LINGTU_GLASS_DEPTH_MAX_SIDE",
    "LINGTU_GLASS_RECON_MIN_INTERVAL_S",
    "LINGTU_GLASS_OBSERVATION_ZENOH",
    "LINGTU_TRT_CACHE_DIR",
    "LINGTU_PERCEPTION_DETECTOR",
)


def _nav_camera_environment(
    *,
    env_spec: EnvSpec,
    simulation: Mapping[str, Any] | None,
    roles: tuple[str, ...],
) -> dict[str, str]:
    if "nav" not in roles:
        return {}
    env_out: dict[str, str] = {}
    for key in _GLASS_FORWARD_ENV_KEYS:
        val = str(os.environ.get(key) or "").strip()
        if val:
            env_out[key] = val
    if env_spec.name == "real":
        env_out["LINGTU_NAV_GLASS_DEPTH_ENABLED"] = "1" if "camera" in roles else "0"
        cam = getattr(env_spec.robot_config, "camera", None)
        if cam is not None:
            pose = (
                float(cam.position_x),
                float(cam.position_y),
                float(cam.position_z),
                float(cam.roll),
                float(cam.pitch),
                float(cam.yaw),
            )
            if any(abs(v) > 1e-6 for v in pose):
                env_out["LINGTU_NAV_CAMERA_TO_BODY"] = ",".join(f"{v:.6f}" for v in pose)
            env_out["LINGTU_NAV_DEPTH_SCALE"] = f"{float(cam.depth_scale):.6g}"
        lidar = getattr(env_spec.robot_config, "lidar", None)
        spec_min = getattr(lidar, "glass_spec_intensity_min", None)
        if spec_min is not None and math.isfinite(float(spec_min)) and float(spec_min) >= 0.0:
            env_out["LINGTU_NAV_GLASS_SPEC_INTENSITY_MIN"] = f"{float(spec_min):.6g}"
        return env_out
    if env_spec.name == "sim" and isinstance(simulation, Mapping):
        streams = simulation.get("sensor_plan", {}).get("streams", {})
        depth_streams = streams.get("depth", ()) if isinstance(streams, Mapping) else ()
        if depth_streams:
            extrinsic = depth_streams[0].get("extrinsic", {})
            pos = extrinsic.get("position_m")
            quat = extrinsic.get("quaternion_wxyz")
            if isinstance(pos, Sequence) and len(pos) == 3 and isinstance(quat, Sequence) and len(quat) == 4:
                roll, pitch, yaw = _quat_wxyz_to_zyx_rpy(quat)
                pose = (float(pos[0]), float(pos[1]), float(pos[2]), roll, pitch, yaw)
                env_out["LINGTU_NAV_CAMERA_TO_BODY"] = ",".join(f"{v:.6f}" for v in pose)
                env_out["LINGTU_NAV_DEPTH_SCALE"] = "0.001"
                env_out["LINGTU_NAV_GLASS_DEPTH_ENABLED"] = "1"
    return env_out


def _process_environment(
    *,
    product: str,
    settings: Mapping[str, Any],
    env_spec: EnvSpec,
    native_environment: Mapping[str, str],
    lifecycle: Mapping[str, Any],
    roles: tuple[str, ...],
    process_control: str,
    simulation: Mapping[str, Any] | None = None,
) -> dict[str, str]:
    environment = {
        key: value
        for key, value in native_environment.items()
        if key not in NATIVE_NAV_ENVIRONMENT.values()
    }
    if "maps" in roles:
        environment["LINGTU_MAPD_EAGER_LAYERS"] = "1" if product == "map" else "0"
    if "traversability" in roles:
        max_pitch_rad = (
            getattr(env_spec.robot_config.geometry, "max_climb_pitch_rad", None)
            if env_spec.robot_config is not None
            else None
        )
        environment["LINGTU_TRAVERSABILITY_TERRAIN_HARD_SLOPE_DEG"] = (
            _traversability_hard_slope_deg(max_pitch_rad)
        )
    # Persistent online stacks leave LINGTU_EXPLORE_ROUTE unset so lingtu_traversability_dds
    # tracks /maps/state dynamically across live <-> saved-map explore transitions.
    if "traversability" in roles and lifecycle.get("switch_policy") != "online":
        environment["LINGTU_EXPLORE_ROUTE"] = (
            "live" if lifecycle["slam_mode"] in {"mapping", "odometry"} else "map"
        )
    if "maps" in roles:
        environment.update(mapd_environment(settings["maps"], native_environment))
    if "slam" in roles:
        environment.update(slam_environment(settings["slam"], simulation=env_spec.name == "sim"))
    if "explore" in roles:
        environment.update(explore_environment(settings["explore"]))
    if env_spec.name == "real":
        environment["LINGTU_WEBRTC_URL"] = ""
        robot_config = env_spec.robot_config
        if robot_config is None:
            raise RuntimeError("real Env resolved without RobotConfig")
        if "camera" in roles:
            environment.update(camera_environment(settings["camera"], robot_config.camera, include_video="video" in roles))
        driver = robot_config.driver
        speed = robot_config.speed
        safety = robot_config.safety
        robot_config_path_value: str | None = None
        if env_spec.robot_config_ref is not None:
            try:
                robot_config_path_value = env_spec.robot_config_ref.relative_to(_REPO_ROOT).as_posix()
            except ValueError:
                robot_config_path_value = str(env_spec.robot_config_ref)
        values = {
            "LINGTU_CONFIG_PATH": robot_config_path_value,
            "LINGTU_DRIVER_BACKEND": driver.backend,
            "LINGTU_DRIVER_TARGET": driver.target,
            "LINGTU_DRIVER_NETWORK_INTERFACE": driver.network_interface,
            "LINGTU_DRIVER_NETWORK_ADDRESS": driver.network_address,
            "LINGTU_DRIVER_PROBE_IP": driver.probe_ip,
            "LINGTU_DDS_NETWORK_INTERFACE": driver.network_interface,
            "LINGTU_DRIVER_MAX_LINEAR_MPS": speed.max_linear,
            "LINGTU_DRIVER_MAX_ANGULAR_RPS": speed.max_angular,
            "LINGTU_DRIVER_CMD_TIMEOUT_MS": safety.cmd_vel_timeout_ms,
            "LINGTU_DRIVER_TILT_LIMIT_DEG": safety.tilt_limit_deg,
            "LINGTU_DRIVER_POLL_HZ": driver.control_rate,
            "LINGTU_DRIVER_RECONNECT_MS": driver.reconnect_interval * 1000.0,
            "LINGTU_DRIVER_TLS_CA_FILE": driver.tls_ca_file.strip() or None,
            "LINGTU_DRIVER_TLS_CERT_FILE": driver.tls_cert_file.strip() or None,
            "LINGTU_DRIVER_TLS_KEY_FILE": driver.tls_key_file.strip() or None,
            "LINGTU_DRIVER_TLS_SERVER_NAME": driver.tls_server_name.strip() or None,
            "LINGTU_DRIVER_STAIRS_UP_PROFILE": driver.stairs_up_profile,
            "LINGTU_DRIVER_STAIRS_DOWN_PROFILE": driver.stairs_down_profile,
        }
        if driver.backend == "go2":
            interface = driver.network_interface.strip()
            if re.fullmatch(r"[A-Za-z0-9_.:-]+", interface) is None:
                raise ValueError("Go2 driver network interface is invalid")
            values["CYCLONEDDS_URI"] = (
                "<CycloneDDS><Domain><General><NetworkInterfaceAddress>"
                f"{interface}"
                "</NetworkInterfaceAddress></General></Domain></CycloneDDS>"
            )
        if "slam" in roles:
            values["LINGTU_SLAM_CONFIG"] = (
                env_spec.slam_config_ref.relative_to(_REPO_ROOT).as_posix()
                if env_spec.slam_config_ref is not None
                else None
            )
            if robot_config.gnss.enabled:
                gnss = robot_config.gnss
                off = gnss.antenna_offset
                values.update(
                    {
                        "LINGTU_SLAM_GNSS_ENABLED": "1",
                        "LINGTU_SLAM_GNSS_ANTENNA_OFFSET_M": f"{off.x},{off.y},{off.z}",
                        "LINGTU_SLAM_GNSS_BASELINE_LENGTH_M": gnss.baseline_length_m,
                        "LINGTU_SLAM_GNSS_BASELINE_LENGTH_TOL_M": gnss.baseline_length_tol_m,
                        "LINGTU_SLAM_GNSS_MAX_RTCM_AGE_S": gnss.max_rtcm_age_s,
                    }
                )
            else:
                values["LINGTU_SLAM_GNSS_ENABLED"] = "0"
        if "gnss" in roles:
            gnss = robot_config.gnss
            values.update(
                {
                    "LINGTU_GNSS_DEVICE": gnss.device,
                    "LINGTU_GNSS_BAUD": gnss.baud,
                    "LINGTU_GNSS_BASELINE_YAW_OFFSET_DEG": gnss.baseline_yaw_offset_deg,
                    "LINGTU_GNSS_TIME_OFFSET_S": gnss.time_offset_s,
                    "LINGTU_GNSS_INIT_UM982": "1" if gnss.init_um982 else "0",
                    "LINGTU_GNSS_STATUS_FILE": "/dev/shm/lingtu/gnss_status.json",
                }
            )
        if "lidar" in roles:
            environment.update(lidar_environment(settings["lidar"], robot_config))
            values.update(
                {
                    "LINGTU_LIVOX_LIDAR_IP": env_spec.lidar_ip,
                    "LINGTU_LIVOX_HOST_IP": env_spec.lidar_host_ip,
                    "LINGTU_LIVOX_NET_IFACE": env_spec.lidar_network_interface,
                }
            )
        environment.update(
            {key: str(value) for key, value in values.items() if value is not None}
        )
    elif "slam" in roles:
        environment["LINGTU_SLAM_CONFIG"] = (
            _SIM_TRUTH_SLAM_CONFIG
            if env_spec.config.localization == "truth"
            else _SIM_LTLIO_SLAM_CONFIG
        )
    navigation = settings.get("native_nav", {})
    local_planners = navigation.get("local_planners", [navigation.get("local_planner", "scan")])
    qualified = env_spec.implementation.get("local_planners", ())
    local_planners = [name for name in local_planners if name in qualified]
    if "nav" in roles:
        environment["LINGTU_NAV_LOCAL_PLANNERS"] = ",".join(local_planners)
        environment.update(
            _nav_camera_environment(
                env_spec=env_spec,
                simulation=simulation,
                roles=roles,
            )
        )
    if process_control == "subprocess":
        # SimProcessManager injects runtime identity after publishing the RunPlan.
        environment.pop("LINGTU_PRODUCT", None)
        if "slam" in roles:
            environment["LINGTU_SLAM_MODE"] = str(lifecycle["slam_mode"])
    # Prevent OpenMP/BLAS and Rust worker-pool thread oversubscription across concurrent
    # native daemons on 6-8 core ARM64 boards (callers may still override via env).
    environment.setdefault("OMP_NUM_THREADS", "1")
    environment.setdefault("OPENBLAS_NUM_THREADS", "1")
    environment.setdefault("MKL_NUM_THREADS", "1")
    environment.setdefault("LINGTU_SLAM_THREADS", "3")
    environment.setdefault("LINGTU_NAV_THREADS", "3")
    environment.setdefault("LINGTU_MLS_THREADS", "2")
    environment.setdefault("LINGTU_MAP_THREADS", "2")
    environment.setdefault("LINGTU_GATEWAY_THREADS", "1")
    environment.setdefault("LINGTU_GATEWAY_WORKER_THREADS", "2")
    return environment


_REPO_ROOT = Path(__file__).resolve().parents[3]


def _product_roles(
    product_spec: Mapping[str, Any],
    *,
    product: str,
) -> tuple[str, ...]:
    value = product_spec.get("processes")
    if not isinstance(value, list | tuple):
        raise ValueError(f"Product {product!r} must declare processes as a list")
    roles = tuple(value)
    if (
        not roles
        or any(not valid_process_name(role) for role in roles)
        or len(set(roles)) != len(roles)
    ):
        raise ValueError(f"Product {product!r} has invalid or duplicate process roles")
    return roles


def _env_parameters(
    *,
    env: str,
    implementation: Mapping[str, Any],
    env_spec: Any,
) -> Mapping[str, Any]:
    if not isinstance(env_spec, Mapping):
        raise ValueError(f"unknown Runtime Graph env: {env}")
    value = implementation.get(
        "parameter_overrides",
        env_spec.get("parameter_overrides", {}),
    )
    if value is None:
        return {}
    if not isinstance(value, Mapping):
        raise ValueError(f"Env {env!r} parameter_overrides must be a mapping")
    return value


def _traversability_hard_slope_deg(max_climb_pitch_rad: float | None) -> str:
    """Derive 0.20 m voxel hard-slope ceiling (deg) from robot climb pitch + nosing margin."""
    if max_climb_pitch_rad is None or not math.isfinite(float(max_climb_pitch_rad)):
        return "45"
    deg = min(45.0, max(25.0, math.degrees(float(max_climb_pitch_rad)) + 8.0))
    return str(int(round(deg)))


def _traversability_publish_hz(
    *,
    env: str,
    implementation: Mapping[str, Any],
    env_spec: Any,
) -> float:
    if not isinstance(env_spec, Mapping):
        raise ValueError(f"unknown Runtime Graph env: {env}")
    raw = implementation.get(
        "traversability_publish_hz",
        env_spec.get("traversability_publish_hz"),
    )
    try:
        value = float(raw)
    except (TypeError, ValueError) as exc:
        raise ValueError(
            f"Env {env!r} traversability_publish_hz must be positive"
        ) from exc
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"Env {env!r} traversability_publish_hz must be positive")
    return value


def _string_tuple(value: Any) -> tuple[str, ...]:
    if value is None:
        return ()
    if isinstance(value, str):
        return (value,)
    if isinstance(value, set | frozenset):
        return tuple(sorted(str(item) for item in value))
    if isinstance(value, list | tuple):
        return tuple(str(item) for item in value)
    return ()
