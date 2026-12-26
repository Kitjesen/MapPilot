"""Compile explicit Product values for the native navigation endpoint."""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any, Mapping

from lingtu.assembly.graph.settings import SYSTEM_SETTINGS_DIR, load_settings

_SCHEMA_VERSION = "lingtu.native_nav_config.v1"
_CONTROL_MODES = frozenset({"autonomy", "teleop", "teleop_avoid"})
_LEGACY_NAV_PARAMETER_KEYS = frozenset(
    {
        "final_waypoint_threshold",
        "waypoint_threshold",
        "path_follower_goal_tolerance",
        "path_follower_lookahead",
        "path_follower_max_speed",
        "path_follower_min_speed",
        "path_follower_max_accel",
    }
)
_GLOBAL_PLANNERS = frozenset({"octoplanner3d"})
_LOCAL_PLANNERS = frozenset({"scan"})
NATIVE_NAV_ENVIRONMENT = {
    "control_mode": "LINGTU_NAV_CONTROL_MODE",
    "global_planner": "NAV_GLOBAL_PLANNER",
    "local_planner": "LINGTU_NAV_LOCAL_PLANNER_BACKEND",
    "publish_cmd_vel": "LINGTU_NAV_PUBLISH_CMD_VEL",
    "check_obstacle": "LINGTU_NAV_CHECK_OBSTACLE",
    "allow_teleop_takeover": "LINGTU_NAV_ALLOW_TELEOP_TAKEOVER",
    "teleop_local_planner": "LINGTU_TELEOP_LOCAL_PLANNER",
}
NATIVE_NAV_TEXT_FIELDS = frozenset({"control_mode", "global_planner", "local_planner"})
_TUNING_ENVIRONMENT = {
    "status_s": "LINGTU_NAV_STATUS_S",
    "control_loop_deadline_miss_ratio_limit": "LINGTU_NAV_CONTROL_LOOP_DEADLINE_MISS_RATIO_LIMIT",
    "control_loop_p95_utilization_limit": "LINGTU_NAV_CONTROL_LOOP_P95_UTILIZATION_LIMIT",
    "localization_health_max_age_s": "LINGTU_NAV_LOCALIZATION_HEALTH_MAX_AGE_S",
    "driver_control_max_age_s": "LINGTU_NAV_DRIVER_CONTROL_MAX_AGE_S",
    "odom_max_age_s": "LINGTU_NAV_ODOM_MAX_AGE_S",
    "tf_max_age_s": "LINGTU_NAV_TF_MAX_AGE_S",
    "cloud_max_age_s": "LINGTU_NAV_CLOUD_MAX_AGE_S",
    "local_map_debug_points": "LINGTU_NAV_LOCAL_MAP_DEBUG_POINTS",
    "obstacle_voxel_size_m": "LINGTU_NAV_OBSTACLE_VOXEL_SIZE_M",
    "live_obstacle_ray_clear_max_range_m": "LINGTU_NAV_LIVE_OBSTACLE_RAY_CLEAR_MAX_RANGE_M",
    "live_obstacle_min_hits": "LINGTU_NAV_LIVE_OBSTACLE_MIN_HITS",
    "teleop_cmd_max_age_s": "LINGTU_TELEOP_CMD_MAX_AGE_S",
    "teleop_min_motion_speed_mps": "LINGTU_TELEOP_MIN_MOTION_SPEED_MPS",
}
_TUNING_INTEGER_FIELDS = frozenset({
    "local_map_debug_points",
    "live_obstacle_min_hits",
})
_OCTOPLANNER_ENVIRONMENT = {
    "octoplanner3d_max_iterations": "LINGTU_NAV_OCTO_MAX_ITERATIONS",
    "octoplanner3d_snap_search_radius_cells": "LINGTU_NAV_OCTO_SNAP_RADIUS_CELLS",
    "octoplanner3d_body_collision": "LINGTU_NAV_OCTO_BODY_COLLISION",
    "octoplanner3d_ground_support": "LINGTU_NAV_OCTO_GROUND_SUPPORT",
    "octoplanner3d_direct_support_only": "LINGTU_NAV_OCTO_DIRECT_SUPPORT_ONLY",
    "octoplanner3d_search_resolution_m": "LINGTU_NAV_OCTO_SEARCH_RESOLUTION_M",
    "octoplanner3d_surface_closing_radius_m": "LINGTU_NAV_OCTO_SURFACE_CLOSING_RADIUS_M",
    "octoplanner3d_support_height_m": "LINGTU_NAV_OCTO_SUPPORT_HEIGHT_M",
    "octoplanner3d_support_height_tolerance_m": "LINGTU_NAV_OCTO_SUPPORT_HEIGHT_TOLERANCE_M",
    "octoplanner3d_floor_change_penalty": "LINGTU_NAV_OCTO_FLOOR_CHANGE_PENALTY",
    "octoplanner3d_max_step_height": "LINGTU_NAV_OCTO_MAX_STEP_HEIGHT_M",
    "octoplanner3d_max_slope": "LINGTU_NAV_OCTO_MAX_SLOPE",
    "octoplanner3d_obstacle_clearance_radius_cells": "LINGTU_NAV_OCTO_OBSTACLE_CLEARANCE_RADIUS_CELLS",
    "octoplanner3d_obstacle_clearance_weight": "LINGTU_NAV_OCTO_OBSTACLE_CLEARANCE_WEIGHT",
    "octoplanner3d_terminal_goal_tolerance_m": "LINGTU_NAV_OCTO_TERMINAL_GOAL_TOLERANCE_M",
    "octoplanner3d_terminal_goal_xy_tolerance_m": "LINGTU_NAV_OCTO_TERMINAL_GOAL_XY_TOLERANCE_M",
    "octoplanner3d_terminal_goal_z_tolerance_m": "LINGTU_NAV_OCTO_TERMINAL_GOAL_Z_TOLERANCE_M",
}
_ALL_TERRAIN_GEOMETRY_ENVIRONMENT = {
    "lower_body_half_length_m": "LINGTU_NAV_LOWER_BODY_HALF_LENGTH_M",
    "lower_body_half_width_m": "LINGTU_NAV_LOWER_BODY_HALF_WIDTH_M",
    "wheelbase_half_length_m": "LINGTU_NAV_WHEELBASE_HALF_LENGTH_M",
    "track_half_width_m": "LINGTU_NAV_TRACK_HALF_WIDTH_M",
    "max_climb_pitch_rad": "LINGTU_NAV_MAX_CLIMB_PITCH_RAD",
    "min_tread_depth_m": "LINGTU_NAV_MIN_TREAD_DEPTH_M",
}


def local_planner_name(value: Any) -> str:
    """Return one supported local-planner backend name."""

    name = str(value or "").strip().lower()
    if name not in _LOCAL_PLANNERS:
        raise ValueError("local_planner must be scan")
    return name


def render_native_nav_environment(native_nav: Mapping[str, Any]) -> dict[str, str]:
    """Render the small structured navigation contract for process launch."""

    return {
        environment_key: (
            str(native_nav[field])
            if field in NATIVE_NAV_TEXT_FIELDS
            else _env_bool(bool(native_nav[field]))
        )
        for field, environment_key in NATIVE_NAV_ENVIRONMENT.items()
    }


def _finite_number(
    config: Mapping[str, Any],
    key: str,
    default: float | None = None,
    allow_negative: bool = False,
) -> float:
    value = config.get(key, default)
    if isinstance(value, bool):
        raise ValueError(f"{key} must be a finite number")
    try:
        parsed = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{key} must be a finite number") from exc
    if not math.isfinite(parsed):
        raise ValueError(f"{key} must be a finite number")
    if not allow_negative and parsed < 0.0:
        raise ValueError(f"{key} must be non-negative")
    return parsed


def _env_number(value: float) -> str:
    return format(value, ".15g")


def _bool(config: Mapping[str, Any], key: str, default: bool = False) -> bool:
    value = config.get(key, default)
    if isinstance(value, str):
        text = value.strip().lower()
        if text in {"1", "true", "yes", "on"}:
            return True
        if text in {"0", "false", "no", "off"}:
            return False
        raise ValueError(f"{key} must be a boolean")
    return bool(value)


def _env_bool(value: bool) -> str:
    return "1" if value else "0"


def _octoplanner_environment(config: Mapping[str, Any]) -> dict[str, str]:
    return {
        env_name: _env_bool(value) if isinstance(value, bool) else str(value)
        for config_key, env_name in _OCTOPLANNER_ENVIRONMENT.items()
        for value in (config[config_key],)
    }


def _native_nav_mapping(config: Mapping[str, Any]) -> Mapping[str, Any]:
    native_nav = config.get("native_nav") or {}
    if not isinstance(native_nav, Mapping):
        raise ValueError("native_nav must be a mapping")
    return native_nav


def _recovery_config(
    native_nav_config: Mapping[str, Any], defaults: Mapping[str, Any]
) -> dict[str, Any]:
    raw = native_nav_config.get("recovery") or {}
    if not isinstance(raw, Mapping):
        raise ValueError("native_nav.recovery must be a mapping")
    unsupported = sorted(set(raw) - {"translation_speed_mps"})
    if unsupported:
        raise ValueError(
            "native_nav.recovery only accepts translation_speed_mps; removed keys: "
            + ", ".join(unsupported)
        )
    speed = _finite_number({**defaults, **raw}, "translation_speed_mps")
    if speed < 0.0:
        raise ValueError("native_nav.recovery.translation_speed_mps must not be negative")
    return {"translation_speed_mps": speed}


@dataclass(frozen=True)
class NativeNavConfig:
    """Validated native endpoint configuration."""

    product: str
    parameters: Mapping[str, float]
    native_nav: Mapping[str, Any]
    tuning_environment: Mapping[str, str] = field(default_factory=dict)

    def limit_motion(self, max_linear_mps: float, max_angular_rps: float) -> NativeNavConfig:
        """Fit the Product budget inside the selected robot's physical limits."""
        parameters = dict(self.parameters)
        max_planar_mps = math.hypot(max_linear_mps, max_linear_mps)
        for name, limit in (
            ("teleop_max_speed_mps", max_linear_mps),
            ("teleop_max_yaw_rate_rad_s", max_angular_rps),
            ("path_follower_max_speed_mps", max_planar_mps),
            ("path_follower_max_yaw_rate_rad_s", max_angular_rps),
        ):
            parameters[name] = min(parameters[name], limit)
        parameters["path_follower_min_speed_mps"] = min(
            parameters["path_follower_min_speed_mps"], parameters["path_follower_max_speed_mps"]
        )
        recovery = dict(self.native_nav["recovery"])
        recovery["translation_speed_mps"] = min(recovery["translation_speed_mps"], max_planar_mps)
        return replace(self, parameters=parameters, native_nav={**self.native_nav, "recovery": recovery})

    @property
    def environment(self) -> dict[str, str]:
        """Return the exact environment consumed by the native endpoint."""

        parameters = self.parameters
        native_nav = self.native_nav
        recovery = native_nav["recovery"]
        octo = native_nav["octoplanner3d"]
        env = {
            **render_native_nav_environment(native_nav),
            **self.tuning_environment,
            "LINGTU_NAV_DDS_TICK_HZ": _env_number(parameters["tick_hz"]),
            "LINGTU_NAV_GOAL_REACHED_M": _env_number(parameters["goal_reached_m"]),
            "LINGTU_NAV_GOAL_HEIGHT_TOLERANCE_M": _env_number(
                parameters["goal_height_tolerance_m"]
            ),
            "LINGTU_NAV_SMOOTHER_ENABLED": _env_bool(bool(native_nav["smoothing"])),
            "LINGTU_NAV_SMOOTHER_X_DECEL_MPS2": _env_number(parameters["braking_deceleration_mps2"]),
            "LINGTU_NAV_SMOOTHER_Y_DECEL_MPS2": _env_number(parameters["braking_deceleration_mps2"]),
            "LINGTU_NAV_SMOOTHER_YAW_DECEL_RADPS2": _env_number(parameters["path_follower_max_yaw_accel_rad_s2"]),
            "LINGTU_NAV_PATH_FOLLOWER_MAX_ACCEL_MPS2": _env_number(parameters["path_follower_max_accel_mps2"]),
            "LINGTU_NAV_PATH_FOLLOWER_MAX_SPEED_MPS": _env_number(parameters["path_follower_max_speed_mps"]),
            "LINGTU_NAV_PATH_FOLLOWER_MIN_SPEED_MPS": _env_number(parameters["path_follower_min_speed_mps"]),
            "LINGTU_NAV_PATH_FOLLOWER_MAX_YAW_RATE_RAD_S": _env_number(parameters["path_follower_max_yaw_rate_rad_s"]),
            "LINGTU_NAV_PATH_FOLLOWER_MAX_YAW_ACCEL_RAD_S2": _env_number(
                parameters["path_follower_max_yaw_accel_rad_s2"]
            ),
            "LINGTU_NAV_PATH_FOLLOWER_HEADING_ALIGN_ENTER_RAD": _env_number(
                parameters["path_follower_heading_align_enter_rad"]
            ),
            "LINGTU_NAV_PATH_FOLLOWER_HEADING_ALIGN_EXIT_RAD": _env_number(
                parameters["path_follower_heading_align_exit_rad"]
            ),
            "LINGTU_NAV_RECOVERY_TRANSLATION_SPEED_MPS": _env_number(recovery["translation_speed_mps"]),
            # Native endpoint ABI; the value is the active Product name.
            "LINGTU_PRODUCT": self.product,
            "LINGTU_TELEOP_MAX_SPEED_MPS": _env_number(parameters["teleop_max_speed_mps"]),
            "LINGTU_TELEOP_MAX_YAW_RATE": _env_number(parameters["teleop_max_yaw_rate_rad_s"]),
            "LINGTU_TELEOP_OBSTACLE_MARGIN_M": _env_number(parameters["collision_hard_margin_m"]),
            "LINGTU_NAV_VEHICLE_LENGTH_M": _env_number(parameters["vehicle_length_m"]),
            "LINGTU_NAV_VEHICLE_WIDTH_M": _env_number(parameters["vehicle_width_m"]),
            "LINGTU_NAV_COLLISION_CYLINDER_RADIUS_M": _env_number(parameters["collision_cylinder_radius_m"]),
            "LINGTU_NAV_COLLISION_CYLINDER_OFFSET_M": _env_number(parameters["collision_cylinder_offset_m"]),
            "LINGTU_NAV_COLLISION_CLEARANCE_BELOW_M": _env_number(parameters["collision_clearance_below_m"]),
            "LINGTU_NAV_COLLISION_CLEARANCE_ABOVE_M": _env_number(parameters["collision_clearance_above_m"]),
            "LINGTU_NAV_MAX_STEP_HEIGHT_M": _env_number(parameters["max_step_height_m"]),
            "LINGTU_NAV_SENSOR_OFFSET_X_M": _env_number(parameters["sensor_offset_x_m"]),
            "LINGTU_NAV_SENSOR_OFFSET_Y_M": _env_number(parameters["sensor_offset_y_m"]),
            "LINGTU_NAV_SENSOR_OFFSET_Z_M": _env_number(parameters["sensor_offset_z_m"]),
            "LINGTU_NAV_SENSOR_ROLL_RAD": _env_number(parameters["sensor_roll_rad"]),
            "LINGTU_NAV_SENSOR_PITCH_RAD": _env_number(parameters["sensor_pitch_rad"]),
            "LINGTU_NAV_SENSOR_YAW_RAD": _env_number(parameters["sensor_yaw_rad"]),
        }
        for param_key, env_key in _ALL_TERRAIN_GEOMETRY_ENVIRONMENT.items():
            if param_key in parameters:
                env[env_key] = _env_number(parameters[param_key])
        env.update(_octoplanner_environment(octo))
        return env

    def as_dict(self) -> dict[str, Any]:
        """Return deterministic JSON-ready configuration data."""

        return {
            "schema_version": _SCHEMA_VERSION,
            "product": self.product,
            "parameters": dict(self.parameters),
            "native_nav": dict(self.native_nav),
            "environment": self.environment,
        }


def compile_native_nav_config(
    product: str,
    config: Mapping[str, Any],
    *,
    settings_directory: Path = SYSTEM_SETTINGS_DIR,
) -> NativeNavConfig:
    """Compile native navigation parameters from one explicit Product contract."""

    product_name = str(product).strip()
    if not product_name:
        raise ValueError("native navigation Product must not be empty")
    explicit = _native_nav_mapping(config)
    settings = {"includes": ["control", "global", "local", "follower", "limits", "teleop", "recovery"]}
    load_settings(settings, settings_directory, standalone=True)
    defaults = settings["native_nav"]
    recovery_defaults = defaults.pop("recovery")
    # Bare configurations keep these values tied to the selected mode or goal.
    del defaults["teleop_local_planner"], defaults["goal_height_tolerance_m"]
    native_nav_config = {**defaults, **explicit}
    if "scan_follower" in native_nav_config or "scan_planner" in native_nav_config:
        raise ValueError("SCAN tuning belongs in Product parameters: scan_follower.* and scan_planner.*")
    legacy_keys = sorted(
        (set(config) | set(native_nav_config)) & _LEGACY_NAV_PARAMETER_KEYS
    )
    if legacy_keys:
        raise ValueError(
            "legacy navigation parameters are unsupported: " + ", ".join(legacy_keys)
        )
    raw_control_mode = str(config.get("native_control_mode") or "").strip().lower()
    if not raw_control_mode:
        raise ValueError("native_control_mode must be declared by the compiled Product")
    if raw_control_mode not in _CONTROL_MODES:
        raise ValueError("native_control_mode must be autonomy, teleop, or teleop_avoid")
    global_planner = str(native_nav_config.get("global_planner") or defaults["global_planner"]).strip().lower()
    if global_planner not in _GLOBAL_PLANNERS:
        raise ValueError("native_nav.global_planner must be octoplanner3d")
    try:
        local_planner = local_planner_name(native_nav_config.get("local_planner") or defaults["local_planner"])
    except ValueError as exc:
        raise ValueError("native_nav.local_planner must be scan") from exc
    native_nav = {
        "control_mode": raw_control_mode,
        "global_planner": global_planner,
        "local_planner": local_planner,
        "publish_cmd_vel": _bool(native_nav_config, "publish_cmd_vel"),
        "check_obstacle": _bool(
            native_nav_config,
            "check_obstacle",
            raw_control_mode != "teleop",
        ),
        "allow_teleop_takeover": _bool(
            native_nav_config,
            "allow_teleop_takeover",
            False,
        ),
        "teleop_local_planner": _bool(
            native_nav_config,
            "teleop_local_planner",
            raw_control_mode == "teleop_avoid",
        ),
        "smoothing": _bool(native_nav_config, "smoothing"),
        "recovery": _recovery_config(native_nav_config, recovery_defaults),
    }
    if raw_control_mode == "teleop" and native_nav["check_obstacle"]:
        raise ValueError("native_nav teleop mode must not enable obstacle checks")
    if raw_control_mode == "teleop_avoid" and (
        not native_nav["check_obstacle"]
        or not native_nav["teleop_local_planner"]
    ):
        raise ValueError(
            "native_nav teleop_avoid must enable obstacle checks and teleop local planner"
        )
    vehicle_length_m = _finite_number(config, "vehicle_length_m", 1.0)
    vehicle_width_m = _finite_number(config, "vehicle_width_m", 0.6)
    vehicle_height_m = _finite_number(config, "vehicle_height_m", 0.5)
    raw_step_height = explicit.get("max_step_height_m")
    if raw_step_height is None:
        raw_step_height = config.get("max_step_height_m")
    robot_max_step_height_m: float | None = None
    if raw_step_height is not None:
        robot_max_step_height_m = _finite_number(
            {"max_step_height_m": raw_step_height}, "max_step_height_m"
        )
        if robot_max_step_height_m <= 0.0:
            raise ValueError("max_step_height_m must be positive")
    native_nav["octoplanner3d"] = {
        key: explicit.get(key, config.get(key, defaults[key]))
        for key in _OCTOPLANNER_ENVIRONMENT
    }
    # Explicit global.max_step_height_m wins for 0.20 m MLS graphs; fall back to robot geometry when unset/0.
    raw_octo_step = explicit.get(
        "octoplanner3d_max_step_height", config.get("octoplanner3d_max_step_height")
    )
    if raw_octo_step is None or (
        isinstance(raw_octo_step, (int, float))
        and not isinstance(raw_octo_step, bool)
        and raw_octo_step <= 0.0
    ):
        native_nav["octoplanner3d"]["octoplanner3d_max_step_height"] = (
            robot_max_step_height_m
            if robot_max_step_height_m is not None
            else defaults["octoplanner3d_max_step_height"]
        )
    max_step_height_m = (
        robot_max_step_height_m
        if robot_max_step_height_m is not None
        else _finite_number(native_nav["octoplanner3d"], "octoplanner3d_max_step_height")
    )
    default_cylinder_radius_m = math.hypot(0.25 * vehicle_length_m, 0.5 * vehicle_width_m)
    goal_reached_m = _finite_number(native_nav_config, "goal_reached_m")
    goal_height_tolerance_m = _finite_number(
        native_nav_config,
        "goal_height_tolerance_m",
        goal_reached_m,
    )
    if goal_height_tolerance_m <= 0.0:
        raise ValueError("native_nav.goal_height_tolerance_m must be positive")
    teleop_max_speed_mps = _finite_number(native_nav_config, "teleop_max_speed_mps")
    # Assisted input limits each body axis; planning limits the velocity norm.
    default_path_speed_mps = defaults["path_follower_max_speed_mps"]
    if raw_control_mode == "teleop_avoid":
        default_path_speed_mps = min(
            default_path_speed_mps, math.hypot(teleop_max_speed_mps, teleop_max_speed_mps)
        )
    parameters = {
        "tick_hz": _finite_number(native_nav_config, "tick_hz"),
        "goal_reached_m": goal_reached_m,
        "goal_height_tolerance_m": goal_height_tolerance_m,
        "path_follower_max_accel_mps2": _finite_number(native_nav_config, "path_follower_max_accel_mps2"),
        "braking_deceleration_mps2": _finite_number(native_nav_config, "braking_deceleration_mps2"),
        "path_follower_max_speed_mps": _finite_number(
            explicit, "path_follower_max_speed_mps", default_path_speed_mps
        ),
        "path_follower_min_speed_mps": _finite_number(native_nav_config, "path_follower_min_speed_mps"),
        "path_follower_max_yaw_rate_rad_s": _finite_number(native_nav_config, "path_follower_max_yaw_rate_rad_s"),
        "path_follower_max_yaw_accel_rad_s2": _finite_number(native_nav_config, "path_follower_max_yaw_accel_rad_s2"),
        "path_follower_heading_align_enter_rad": _finite_number(native_nav_config, "path_follower_heading_align_enter_rad"),
        "path_follower_heading_align_exit_rad": _finite_number(native_nav_config, "path_follower_heading_align_exit_rad"),
        "teleop_max_speed_mps": teleop_max_speed_mps,
        "teleop_max_yaw_rate_rad_s": _finite_number(native_nav_config, "teleop_max_yaw_rate_rad_s"),
        "vehicle_length_m": vehicle_length_m,
        "vehicle_width_m": vehicle_width_m,
        "collision_hard_margin_m": _finite_number(
            config, "collision_hard_margin_m", 0.08
        ),
        "collision_cylinder_radius_m": _finite_number(
            config, "collision_cylinder_radius_m", default_cylinder_radius_m
        ),
        "collision_cylinder_offset_m": _finite_number(
            config, "collision_cylinder_offset_m", 0.25 * vehicle_length_m
        ),
        "collision_clearance_below_m": _finite_number(
            config, "collision_clearance_below_m", 0.5 * vehicle_height_m
        ),
        "collision_clearance_above_m": _finite_number(
            config, "collision_clearance_above_m", 0.5 * vehicle_height_m
        ),
        "max_step_height_m": max_step_height_m,
        "sensor_offset_x_m": _finite_number(config, "sensor_offset_x_m", 0.0, allow_negative=True),
        "sensor_offset_y_m": _finite_number(config, "sensor_offset_y_m", 0.0, allow_negative=True),
        "sensor_offset_z_m": _finite_number(config, "sensor_offset_z_m", 0.0, allow_negative=True),
        "sensor_roll_rad": _finite_number(config, "sensor_roll_rad", 0.0, allow_negative=True),
        "sensor_pitch_rad": _finite_number(config, "sensor_pitch_rad", 0.0, allow_negative=True),
        "sensor_yaw_rad": _finite_number(config, "sensor_yaw_rad", 0.0, allow_negative=True),
    }
    for key in _ALL_TERRAIN_GEOMETRY_ENVIRONMENT:
        raw_value = explicit.get(key)
        if raw_value is None:
            raw_value = config.get(key)
        if raw_value is not None:
            parsed = _finite_number({key: raw_value}, key)
            if parsed <= 0.0:
                raise ValueError(f"{key} must be positive")
            if key == "max_climb_pitch_rad" and parsed >= math.pi / 2.0:
                raise ValueError("max_climb_pitch_rad must be in (0, pi/2)")
            parameters[key] = parsed
    tuning_environment: dict[str, str] = {}
    for key, env_key in _TUNING_ENVIRONMENT.items():
        if key in _TUNING_INTEGER_FIELDS:
            value = native_nav_config[key]
            if type(value) is not int or value < 0:
                raise ValueError(f"{key} must be a non-negative integer")
            tuning_environment[env_key] = str(value)
        else:
            tuning_environment[env_key] = _env_number(_finite_number(native_nav_config, key))
    if parameters["tick_hz"] <= 0.0 or parameters["tick_hz"] > 100.0:
        raise ValueError("native_nav.tick_hz must be in (0, 100]")
    if parameters["teleop_max_speed_mps"] <= 0.0:
        raise ValueError("teleop_max_speed_mps must be positive")
    if parameters["braking_deceleration_mps2"] <= 0.0:
        raise ValueError("braking_deceleration_mps2 must be positive")
    if parameters["teleop_max_yaw_rate_rad_s"] <= 0.0:
        raise ValueError("teleop_max_yaw_rate_rad_s must be positive")
    if parameters["vehicle_length_m"] <= 0.0:
        raise ValueError("vehicle_length_m must be positive")
    if parameters["vehicle_width_m"] <= 0.0:
        raise ValueError("vehicle_width_m must be positive")
    if parameters["collision_cylinder_radius_m"] <= 0.0:
        raise ValueError("collision_cylinder_radius_m must be positive")
    if parameters["collision_hard_margin_m"] < 0.0:
        raise ValueError("collision_hard_margin_m must be non-negative")
    if parameters["path_follower_min_speed_mps"] > parameters["path_follower_max_speed_mps"]:
        raise ValueError("path_follower_min_speed must not exceed path_follower_max_speed")
    if not 0.0 < parameters["path_follower_heading_align_enter_rad"] <= math.pi:
        raise ValueError(
            "path_follower_heading_align_enter_rad must be in (0, pi]"
        )
    if not 0.0 <= parameters["path_follower_heading_align_exit_rad"] < parameters[
        "path_follower_heading_align_enter_rad"
    ]:
        raise ValueError(
            "path_follower_heading_align_exit_rad must be below the enter angle"
        )
    return NativeNavConfig(product_name, parameters, native_nav, tuning_environment)


__all__ = [
    "NativeNavConfig",
    "compile_native_nav_config",
    "local_planner_name",
]
