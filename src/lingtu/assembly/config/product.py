"""Resolve the Python Host portion of one Product in one Env."""

from __future__ import annotations

import math
import os
from collections.abc import Mapping
from copy import deepcopy
from dataclasses import dataclass, replace
from pathlib import Path
from types import MappingProxyType
from typing import Any

import yaml

from lingtu.assembly.config.native_navigation import local_planner_name
from lingtu.assembly.graph.loader import (
    PRODUCT_HOST_CAPABILITIES,
    PRODUCT_HOST_FIELDS,
    RuntimeGraph,
    load_runtime_graph,
    resolve_product_variant_spec,
)
from lingtu.products import ProductName, product_name
from runtime.config import RobotConfig, load_config
from runtime.tf.frames import map_frame_id

DEFAULT_GATEWAY_PORT = 5050

_REPO_ROOT = Path(__file__).resolve().parents[4]
_ROBOT_MODELS_ROOT = _REPO_ROOT / "config" / "robots"
_ENV_NAMES = ("real", "sim")
_RESERVED_PRODUCT_OVERRIDE_KEYS = frozenset(
    {
        "env",
        "_env",
        "env_config",
        "backend",
        "_env_backend",
        "robot",
        "driver_backend",
        "_driver_backend",
        "driver_target",
        "driver_network_interface",
        "driver_network_address",
        "driver_probe_ip",
        "driver_control_rate",
        "driver_reconnect_interval",
        "driver_max_linear_mps",
        "driver_max_angular_rps",
        "driver_cmd_timeout_ms",
        "driver_tls_ca_file",
        "driver_tls_cert_file",
        "driver_tls_key_file",
        "driver_tls_server_name",
        "robot_config",
        "_robot_config_ref",
        "_slam_config_ref",
        "lidar_extrinsic_profile",
        "lidar_ip",
        "lidar_host_ip",
        "lidar_network_interface",
        "vehicle_length_m",
        "vehicle_width_m",
        "collision_hard_margin_m",
        "collision_cylinder_radius_m",
        "collision_cylinder_offset_m",
        "collision_clearance_below_m",
        "collision_clearance_above_m",
        "lower_body_half_length_m",
        "lower_body_half_width_m",
        "wheelbase_half_length_m",
        "track_half_width_m",
        "max_step_height_m",
        "max_climb_pitch_rad",
        "min_tread_depth_m",
        "sensor_offset_x_m",
        "sensor_offset_y_m",
        "sensor_offset_z_m",
        "product_variant",
        "_product_variant",
        "endpoint_transport",
        "_endpoint_transport",
        "endpoint_contract",
        "_endpoint_contract",
        "slam_mode",
        "slam_profile",
    }
)

_COMMON_HOST_DEFAULTS: Mapping[str, Any] = MappingProxyType(
    {
        "gateway_port": DEFAULT_GATEWAY_PORT,
        "planning_frame_id": map_frame_id(),
    }
)

_HOST_CAPABILITY_FLAGS = {
    "gateway": "enable_gateway",
    "conversation": "enable_conversation",
    "operator_motion": "enable_teleop",
    "navigation_skills": "enable_navigation",
    "goal_commands": "enable_goals",
    "semantic": "enable_semantic",
    "semantic_planning": "enable_semantic_planning",
    "inspection_evidence": "enable_inspection_evidence",
}

@dataclass(frozen=True)
class EnvConfig:
    """Internal implementation selection for an Env.

    ``backend`` is required only for ``sim``. It is configuration beneath the
    Env identity and never becomes a third runtime identity.
    """

    backend: str | None = None
    viewer: bool = False
    localization: str | None = None
    session: str | None = None


@dataclass(frozen=True)
class EnvSpec:
    """Resolved Env implementation and its optional physical RobotConfig."""

    name: str
    robot: str
    config: EnvConfig
    implementation: Mapping[str, Any]
    robot_config_ref: Path | None = None
    robot_config: RobotConfig | None = None
    slam_config_ref: Path | None = None
    lidar_extrinsic_profile: str | None = None
    lidar_ip: str | None = None
    lidar_host_ip: str | None = None
    lidar_network_interface: str | None = None


@dataclass(frozen=True)
class ResolvedProductHostConfig:
    """Resolved Product Host config for one Robot, Product, and Env."""

    robot: str
    product: ProductName
    env: str
    config: Mapping[str, Any]
    product_spec: Mapping[str, Any]
    env_spec: EnvSpec
    product_variant: str | None = None


def resolve_env_spec(
    env: str,
    *,
    robot: str | None = None,
    env_config: EnvConfig | Mapping[str, Any] | None = None,
    graph: RuntimeGraph | None = None,
) -> EnvSpec:
    """Resolve and validate one public ``real`` or ``sim`` Env."""

    env_name = str(env).strip()
    if env_name not in _ENV_NAMES:
        choices = ", ".join(_ENV_NAMES)
        raise ValueError(f"unknown Env '{env_name}' (expected: {choices})")

    graph = graph or load_runtime_graph()
    robot_name, robot_dir, _ = _load_robot_model(robot)
    normalized = _normalize_env_config(
        env_name,
        env_config,
        default_backend=(
            _single_sim_backend(graph) if env_name == "sim" else None
        ),
    )
    selector_config = (
        {"backend": normalized.backend} if normalized.backend is not None else None
    )

    # Keep the runtime-graph import local so Product config remains cheap to import.
    from lingtu.assembly.graph import resolve_env_implementation

    try:
        implementation = resolve_env_implementation(
            env_name,
            graph=graph,
            env_config=selector_config,
        )
    except (KeyError, ValueError) as exc:
        if env_name == "sim" and normalized.backend is not None:
            raise ValueError(
                f"unsupported sim backend '{normalized.backend}'"
            ) from exc
        raise

    if not isinstance(implementation, Mapping):
        raise TypeError(f"Env '{env_name}' implementation must be a mapping")

    implementation_copy = dict(implementation)
    if normalized.localization == "truth":
        if normalized.backend != "mujoco":
            raise ValueError("truth localization requires the MuJoCo backend")
        # The native sensor publisher already owns the truth observation protocol.
        # Resolve that ownership once, before any executable or readiness binding.
        process_definitions = deepcopy(implementation_copy["processes"])
        lidar = process_definitions["lidar_publisher"]
        lidar["provides"] = ["lidar", "slam"]
        for platform in lidar["platforms"].values():
            platform["argv"].append("--navigation-fixture")
        del process_definitions["slam_runtime"]
        implementation_copy["stop_before_start"] = [
            target for target in implementation_copy["stop_before_start"] if target != "slam_runtime"
        ]
        for platform in process_definitions["host_runtime"]["platforms"].values():
            platform["env"].pop("LINGTU_SLAM_CONTROL", None)
            platform["dependencies"] = [
                entry for entry in platform.get("dependencies", [])
                if Path(entry["path"]).name not in {"slamctl", "slamctl.exe"}
            ]
        implementation_copy["processes"] = process_definitions
    if env_name == "real":
        robot_config_ref = _resolve_robot_config_ref(robot_name, robot_dir)
        robot_config = load_config(str(robot_config_ref), required=True)
        slam_config_ref = None
        lidar_extrinsic_profile = None
        lidar_ip = robot_config.lidar.lidar_ip
        lidar_host_ip = robot_config.lidar.host_ip
        lidar_network_interface = robot_config.lidar.network_interface
    else:
        robot_config_ref = None
        robot_config = None
        slam_config_ref = None
        lidar_extrinsic_profile = None
        lidar_ip = None
        lidar_host_ip = None
        lidar_network_interface = None

    return EnvSpec(
        name=env_name,
        robot=robot_name,
        config=normalized,
        implementation=MappingProxyType(implementation_copy),
        robot_config_ref=robot_config_ref,
        robot_config=robot_config,
        slam_config_ref=slam_config_ref,
        lidar_extrinsic_profile=lidar_extrinsic_profile,
        lidar_ip=lidar_ip,
        lidar_host_ip=lidar_host_ip,
        lidar_network_interface=lidar_network_interface,
    )


def resolve_product_host_runtime(
    product: str,
    env: str,
    *,
    robot: str | None = None,
    product_variant: str | None = None,
    local_planner: str | None = None,
    env_config: EnvConfig | Mapping[str, Any] | None = None,
    overrides: Mapping[str, Any] | None = None,
    graph: RuntimeGraph | None = None,
    product_spec_override: Mapping[str, Any] | None = None,
) -> ResolvedProductHostConfig:
    """Resolve one Product Host for exactly one public Env."""

    resolved_product_name = product_name(product)
    graph = graph or load_runtime_graph()
    resolved_product_spec = (
        dict(product_spec_override)
        if product_spec_override is not None
        else resolve_product_variant_spec(
            resolved_product_name,
            graph.products[resolved_product_name],
            product_variant=product_variant,
        )
    )
    if local_planner is not None:
        native_nav = resolved_product_spec.get("native_nav")
        if not isinstance(native_nav, Mapping):
            raise ValueError(
                f"Product {resolved_product_name!r} does not use native local planning"
            )
        selectable = native_nav.get("local_planners")
        selected = local_planner_name(local_planner)
        if selectable is None:
            if native_nav.get("local_planner") is None:
                raise ValueError(
                    f"Product {resolved_product_name!r} does not declare selectable local planners"
                )
            available = (local_planner_name(native_nav.get("local_planner")),)
        elif isinstance(selectable, (list, tuple)) and selectable:
            available = tuple(local_planner_name(value) for value in selectable)
        else:
            raise ValueError(
                f"Product {resolved_product_name!r} has invalid local_planners"
            )
        if selected not in available:
            raise ValueError(
                f"Product {resolved_product_name!r} does not support local planner {selected!r}"
            )
        if selected == "scan" and native_nav.get("tick_hz", 20.0) == 20.0:
            native_nav = {**native_nav, "tick_hz": 50.0}
        resolved_product_spec["native_nav"] = {
            **native_nav,
            "local_planner": selected,
        }
    resolved_product_variant = resolved_product_spec.get("product_variant")
    product_processes = resolved_product_spec.get("processes")
    if not isinstance(product_processes, (list, tuple)):
        raise TypeError(
            f"Product {resolved_product_name!r} processes must be a list"
        )
    slam_mode = str(resolved_product_spec.get("slam_mode") or "").strip().lower()
    uses_lidar = "lidar" in product_processes
    resolved_env = resolve_env_spec(
        env,
        robot=robot,
        env_config=env_config,
        graph=graph,
    )
    if slam_mode == "mapping" and resolved_env.config.localization == "truth":
        raise ValueError(
            f"Product {resolved_product_name!r} with slam_mode='mapping' requires LTLIO localization"
        )
    if uses_lidar and resolved_env.name == "real":
        resolved_env = _with_real_mid360(resolved_env)
        if not all(
            (
                resolved_env.lidar_ip,
                resolved_env.lidar_host_ip,
                resolved_env.lidar_network_interface,
            )
        ):
            raise ValueError(
                f"Robot {resolved_env.robot!r} has incomplete MID-360 network "
                f"configuration for Product {resolved_product_name!r}"
            )
    if product_spec_override is None:
        _require_supported_product(
            resolved_product_name,
            resolved_env,
            product_variant=(
                str(resolved_product_variant)
                if resolved_product_variant is not None
                else None
            ),
        )
    native_nav = resolved_product_spec.get("native_nav")
    if isinstance(native_nav, Mapping):
        selected_local_planner = local_planner_name(
            native_nav.get("local_planner") or "scan"
        )
        declared_local_planners = resolved_env.implementation.get("local_planners")
        if not isinstance(declared_local_planners, (list, tuple)):
            raise ValueError(
                f"Env {resolved_env.name!r} does not declare qualified local planners"
            )
        qualified_local_planners = tuple(
            local_planner_name(value) for value in declared_local_planners
        )
        if selected_local_planner not in qualified_local_planners:
            raise ValueError(
                f"Env {resolved_env.name!r} has not qualified local planner "
                f"{selected_local_planner!r}"
            )
    _reject_reserved_overrides(overrides)

    config = dict(_COMMON_HOST_DEFAULTS)
    config.update(
        _product_host_config(
            resolved_product_spec,
            product=resolved_product_name,
        )
    )

    if resolved_env.name == "real":
        config.setdefault("detector", "bpu")

    host_config = resolved_env.implementation.get("host_config")
    if not isinstance(host_config, Mapping):
        raise TypeError(
            f"Env '{resolved_env.name}' implementation must declare host_config"
        )
    config.update(host_config)

    if slam_mode not in {"mapping", "localization", "odometry", "none"}:
        raise ValueError(
            f"Product {resolved_product_name!r} has unsupported slam_mode {slam_mode!r}"
        )
    config["slam_mode"] = slam_mode
    config["slam_profile"] = "none" if slam_mode == "none" else "native_dds"

    if resolved_env.robot_config is not None:
        robot_config = resolved_env.robot_config
        driver = robot_config.driver
        geometry = robot_config.geometry
        lidar = robot_config.lidar
        camera = robot_config.camera
        config.update(
            {
                "driver_backend": driver.backend,
                "vehicle_length_m": geometry.vehicle_length,
                "vehicle_width_m": geometry.vehicle_width,
                "collision_hard_margin_m": geometry.collision_hard_margin,
                "collision_cylinder_radius_m": geometry.collision_cylinder_radius,
                "collision_cylinder_offset_m": geometry.collision_cylinder_offset,
                "collision_clearance_below_m": geometry.collision_clearance_below,
                "collision_clearance_above_m": geometry.collision_clearance_above,
                "octoplanner3d_support_height_m": geometry.support_height,
                "octoplanner3d_support_height_tolerance_m": geometry.support_height_tolerance,
                # Keep global stair/slope planning decoupled from driver tilt_limit_deg;
                # global.yaml defaults max_slope to 0.0 (step-height gated) unless overridden.
                "sensor_offset_x_m": lidar.offset_x,
                "sensor_offset_y_m": lidar.offset_y,
                "sensor_offset_z_m": lidar.offset_z,
                "sensor_roll_rad": lidar.roll,
                "sensor_pitch_rad": lidar.pitch,
                "sensor_yaw_rad": lidar.yaw,
                "camera_rotate": int(camera.rotate),
            }
        )
        for config_key, value in (
            ("lower_body_half_length_m", geometry.lower_body_half_length),
            ("lower_body_half_width_m", geometry.lower_body_half_width),
            ("wheelbase_half_length_m", geometry.wheelbase_half_length),
            ("track_half_width_m", geometry.track_half_width),
            ("max_step_height_m", geometry.max_step_height),
            ("max_climb_pitch_rad", geometry.max_climb_pitch_rad),
            ("min_tread_depth_m", geometry.min_tread_depth),
        ):
            if value is not None:
                config[config_key] = value
        if uses_lidar:
            config["lidar_ip"] = resolved_env.lidar_ip

    config.update(dict(overrides or {}))
    if config["enable_semantic"] or config["enable_conversation"]:
        config = {**_model_config(graph.root, config["llm"]), **config}
    return ResolvedProductHostConfig(
        robot=resolved_env.robot,
        product=resolved_product_name,
        env=resolved_env.name,
        config=dict(config),
        product_spec=MappingProxyType(dict(resolved_product_spec)),
        env_spec=resolved_env,
        product_variant=(
            str(resolved_product_variant)
            if resolved_product_variant is not None
            else None
        ),
    )


_YAML_LOADER = getattr(yaml, "CSafeLoader", yaml.SafeLoader)


def _model_config(root: Path, backend: str) -> dict[str, Any]:
    path = root / "models.yaml"
    try:
        models = yaml.load(path.read_text(encoding="utf-8"), Loader=_YAML_LOADER)
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f"Cannot read model settings from {path}") from exc
    if not isinstance(models, Mapping) or backend not in models:
        raise ValueError(f"{path} must declare model connection {backend!r}")
    connection = models[backend]
    fields = {"model", "base_url", "api_key_env", "timeout_sec"}
    if not isinstance(connection, Mapping) or set(connection) != fields:
        raise ValueError(f"{path}: {backend!r} requires {', '.join(sorted(fields))}")
    for field in ("model", "base_url", "api_key_env"):
        value = connection[field]
        if not isinstance(value, str) or (field != "base_url" and not value.strip()):
            raise ValueError(f"{path}: {backend!r}.{field} must be a string")
    timeout = connection["timeout_sec"]
    if (
        isinstance(timeout, bool)
        or not isinstance(timeout, (int, float))
        or not math.isfinite(timeout)
        or timeout <= 0
    ):
        raise ValueError(f"{path}: {backend!r}.timeout_sec must be positive and finite")
    return {f"llm_{key}": value for key, value in connection.items()}


def _product_host_config(
    product_spec: Mapping[str, Any],
    *,
    product: str,
) -> dict[str, Any]:
    host = product_spec.get("host")
    if not isinstance(host, Mapping):
        raise ValueError(f"Product {product!r} must declare host")
    unknown_fields = sorted(set(host) - PRODUCT_HOST_FIELDS)
    if unknown_fields:
        raise ValueError(
            f"Product {product!r} has unknown host fields: {', '.join(unknown_fields)}"
        )
    raw_capabilities = host.get("capabilities")
    if not isinstance(raw_capabilities, (list, tuple)):
        raise ValueError(f"Product {product!r} host.capabilities must be a list")
    capabilities = tuple(str(value) for value in raw_capabilities)
    unknown = sorted(set(capabilities) - PRODUCT_HOST_CAPABILITIES)
    if unknown:
        raise ValueError(
            f"Product {product!r} has unknown Host capabilities: {', '.join(unknown)}"
        )
    if len(set(capabilities)) != len(capabilities):
        raise ValueError(f"Product {product!r} host.capabilities must be unique")

    config = {
        flag: capability in capabilities
        for capability, flag in _HOST_CAPABILITY_FLAGS.items()
    }
    config["exploration_backend"] = (
        "tare" if "exploration_adapter" in capabilities else "none"
    )
    config.update(
        {
            str(key): value
            for key, value in host.items()
            if key != "capabilities"
        }
    )
    return config


def resolve_product_host_config(
    product: str,
    env: str,
    *,
    robot: str | None = None,
    product_variant: str | None = None,
    env_config: EnvConfig | Mapping[str, Any] | None = None,
    overrides: Mapping[str, Any] | None = None,
    **inline_overrides: Any,
) -> dict[str, Any]:
    """Return HostBuilder kwargs for the Host inside one Product."""

    merged_overrides = dict(overrides or {})
    merged_overrides.update(inline_overrides)
    _reject_reserved_overrides(merged_overrides)
    resolved = resolve_product_host_runtime(
        product,
        env,
        robot=robot,
        product_variant=product_variant,
        env_config=env_config,
        overrides=merged_overrides,
    )
    return dict(resolved.config)


def _load_robot_model(
    robot: str | None,
) -> tuple[str, Path, Mapping[str, Any]]:
    models: dict[str, Path] = {}
    for path in sorted(_ROBOT_MODELS_ROOT.glob("*/*/model.yaml")):
        model_id = path.parent.relative_to(_ROBOT_MODELS_ROOT).as_posix()
        models[model_id] = path

    requested = str(robot or "").strip()
    if not requested:
        raise ValueError("Robot is required")
    path = models.get(requested)
    if path is None:
        raise ValueError(f"unknown Robot {requested!r}")
    payload = yaml.load(path.read_text(encoding="utf-8"), Loader=_YAML_LOADER)
    if not isinstance(payload, Mapping):
        raise TypeError(f"Robot model must be a mapping: {path}")
    return requested, path.parent, payload


def _resolve_mid360_config(
    robot: str,
    robot_dir: Path,
    model: Mapping[str, Any],
) -> tuple[Path | None, str | None]:
    sensors = model.get("sensors")
    if sensors is None:
        return None, None
    if not isinstance(sensors, Mapping):
        raise TypeError(f"Robot {robot!r} must declare sensors")
    mid360 = sensors.get("mid360")
    if mid360 is None:
        return None, None
    if not isinstance(mid360, Mapping):
        raise TypeError(f"Robot {robot!r} must declare sensors.mid360")

    raw_config = mid360.get("ltlio_config")
    if not isinstance(raw_config, str) or not raw_config.strip():
        raise TypeError(
            f"Robot {robot!r} sensors.mid360.ltlio_config must be a string"
        )
    config_ref = (robot_dir / raw_config.strip()).resolve()
    if not config_ref.is_file():
        raise FileNotFoundError(
            f"Robot {robot!r} MID-360 LTLIO config not found: {config_ref}"
        )

    raw_profile = mid360.get("extrinsic_profile")
    if not isinstance(raw_profile, str) or not raw_profile.strip():
        raise TypeError(
            f"Robot {robot!r} sensors.mid360.extrinsic_profile must be a string"
        )
    return config_ref, raw_profile.strip()


def _with_real_mid360(env: EnvSpec) -> EnvSpec:
    _, robot_dir, model = _load_robot_model(env.robot)
    config_ref, profile = _resolve_mid360_config(env.robot, robot_dir, model)
    if config_ref is None or profile is None:
        raise ValueError(f"Robot {env.robot!r} has no MID-360 configuration")
    robot_config = env.robot_config
    if robot_config is None:
        raise RuntimeError("real Env resolved without RobotConfig")

    return replace(
        env,
        slam_config_ref=config_ref,
        lidar_extrinsic_profile=profile,
    )


def _normalize_env_config(
    env: str,
    env_config: EnvConfig | Mapping[str, Any] | None,
    *,
    default_backend: str | None = None,
) -> EnvConfig:
    localization_explicit = isinstance(env_config, Mapping) and "localization" in env_config
    if env_config is None:
        normalized = EnvConfig()
    elif isinstance(env_config, EnvConfig):
        normalized = env_config
    elif isinstance(env_config, Mapping):
        unknown = sorted(set(env_config) - {"backend", "viewer", "localization", "session"})
        if unknown:
            joined = ", ".join(str(key) for key in unknown)
            raise TypeError(f"unsupported env_config field(s): {joined}")
        normalized = EnvConfig(
            backend=env_config.get("backend"),
            viewer=env_config.get("viewer", False),
            localization=env_config.get("localization"),
            session=env_config.get("session"),
        )
    else:
        raise TypeError("env_config must be EnvConfig, a mapping, or None")

    if not isinstance(normalized.viewer, bool):
        raise TypeError("env_config.viewer must be bool")
    if normalized.session is not None:
        if env != "sim":
            raise ValueError("real Env does not accept env_config.session")
        if not isinstance(normalized.session, str) or not normalized.session.strip():
            raise TypeError("env_config.session must be a non-empty string")
        normalized = replace(normalized, session=normalized.session.strip())

    backend = normalized.backend or default_backend
    if backend is not None:
        if not isinstance(backend, str) or not backend.strip():
            raise TypeError("env_config.backend must be a non-empty string")
        normalized = replace(normalized, backend=backend.strip())

    localization = normalized.localization
    if localization is None:
        if localization_explicit:
            raise TypeError("env_config.localization must be a non-empty string")
        localization = "ltlio"
    if not isinstance(localization, str) or not localization.strip():
        raise TypeError("env_config.localization must be a non-empty string")
    localization = localization.strip().lower()
    if localization not in {"ltlio", "truth"}:
        raise ValueError("env_config.localization must be 'ltlio' or 'truth'")
    normalized = replace(normalized, localization=localization)
    if env == "real" and localization == "truth":
        raise ValueError("real Env does not accept env_config.localization='truth'")

    if env == "real" and normalized.backend is not None:
        raise ValueError("real Env does not accept env_config.backend")
    if env == "real" and normalized.viewer:
        raise ValueError("real Env does not accept env_config.viewer")
    if env == "sim" and normalized.backend is None:
        raise ValueError("sim env_config.backend is required")
    return normalized


def _single_sim_backend(graph: RuntimeGraph) -> str | None:
    sim = graph.envs.get("sim")
    if not isinstance(sim, Mapping):
        return None
    backends = sim.get("backends")
    if not isinstance(backends, Mapping) or len(backends) != 1:
        return None
    return str(next(iter(backends))).strip() or None


def _resolve_robot_config_ref(robot: str, robot_dir: Path) -> Path:
    override = str(os.environ.get("LINGTU_ROBOT_CONFIG") or "").strip()
    if override:
        candidate = Path(override).expanduser().resolve()
        if not candidate.is_file():
            raise FileNotFoundError(
                f"LINGTU_ROBOT_CONFIG for robot {robot!r} not found: {candidate}"
            )
        return candidate
    candidate = (robot_dir / "robot.yaml").resolve()
    if not candidate.is_file():
        raise FileNotFoundError(
            f"Robot {robot!r} has no real RobotConfig: {candidate}"
        )
    return candidate


def _require_supported_product(
    product: str,
    env: EnvSpec,
    *,
    product_variant: str | None,
) -> None:
    supported = env.implementation.get("supported_products")
    if not isinstance(supported, (list, tuple)) or not all(
        isinstance(item, str) for item in supported
    ):
        raise TypeError(
            f"Env '{env.name}' implementation must declare supported_products"
        )
    if product not in supported:
        backend = (
            f" backend '{env.config.backend}'"
            if env.config.backend is not None
            else ""
        )
        raise ValueError(
            f"Env '{env.name}'{backend} does not support Product '{product}'"
        )

    variant_limits = env.implementation.get("supported_product_variants")
    if variant_limits is None:
        return
    if not isinstance(variant_limits, Mapping):
        raise TypeError(
            f"Env '{env.name}' implementation supported_product_variants "
            "must be a mapping"
        )
    allowed = variant_limits.get(product)
    if allowed is None:
        return
    if (
        not isinstance(allowed, (list, tuple))
        or not allowed
        or not all(
            isinstance(item, str)
            and bool(item.strip())
            and item == item.strip()
            for item in allowed
        )
        or len(set(allowed)) != len(allowed)
    ):
        raise TypeError(
            f"Env '{env.name}' implementation Product '{product}' variant "
            "limits must be a non-empty string list"
        )
    if product_variant not in allowed:
        backend = (
            f" backend '{env.config.backend}'"
            if env.config.backend is not None
            else ""
        )
        raise ValueError(
            f"Env '{env.name}'{backend} does not support Product '{product}' "
            f"variant {product_variant!r}"
        )


def _reject_reserved_overrides(overrides: Mapping[str, Any] | None) -> None:
    if not overrides:
        return
    reserved = sorted(
        key
        for key in overrides
        if key in _RESERVED_PRODUCT_OVERRIDE_KEYS or key.endswith("_preset")
    )
    if reserved:
        joined = ", ".join(reserved)
        raise TypeError(f"reserved Product resolution key(s): {joined}")


__all__ = [
    "EnvConfig",
    "EnvSpec",
    "ResolvedProductHostConfig",
    "resolve_env_spec",
    "resolve_product_host_config",
    "resolve_product_host_runtime",
]
