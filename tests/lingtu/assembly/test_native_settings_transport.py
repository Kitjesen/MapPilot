"""Every navd setting default must reach the field through the RunPlan.

Pure-Rust navd parses compiled RunPlan environment variables into NavdConfig.
A setting field that only relies on its compiled Rust default would need a
binary rebuild after a YAML edit, while a field sent by the RunPlan takes
effect from the next compiled RunPlan.
"""

from __future__ import annotations

import re
from pathlib import Path

from lingtu.assembly.compile_plan import compile_run_plan

ROOT = Path(__file__).resolve().parents[3]
NAVD_CONFIG = ROOT / "src/kernels/nav/nav_rt/src/navd.rs"

# Session-bound paths/identities and internal pure-Rust navd overrides not owned
# by the compiled RunPlan setting tables.
_NON_RUNPLAN_FIELDS = frozenset(
    {
        "domain_id",
        "product_session_id",
        "map_path",
        "map_id",
        "map_content_epoch",
        "map_frame",
        "status_file",
        "stop_file",
        "estop_latch_file",
        "geofence_file",
        "inspection_dir",
        "obstacle_voxel_size_m",
        "live_obstacle_inflation_radius_m",
        "local_block_replan_timeout_s",
        "max_recoveries",
        "recovery_rotate_speed",
        "recovery_timeout_s",
        "require_localization_health",
        "scan_local_enabled",
        "mppi_local_enabled",  # Env/CLI-only navd toggle, not owned by settings YAML.
    }
)

_REQUIRED_SETTINGS_FIELDS = frozenset(
    {
        "tick_hz",
        "status_s",
        "control_mode",
        "publish_cmd_vel",
        "check_obstacle",
        "allow_teleop_takeover",
        "teleop_local_planner",
        "max_speed_mps",
        "min_speed_mps",
        "max_accel_mps2",
        "max_yaw_rate_rad_s",
        "max_yaw_accel_rad_s2",
        "lookahead_m",
        "teleop_max_speed_mps",
        "teleop_max_yaw_rate",
        "velocity_smoother_enabled",
        "goal_reached_m",
        "sensor_offset_x_m",
        "sensor_offset_y_m",
        "sensor_offset_z_m",
        "collision_cylinder_radius_m",
        "collision_cylinder_offset_m",
        "collision_clearance_below_m",
        "collision_clearance_above_m",
        "live_obstacle_ray_clear_max_range_m",
        "odom_max_age_s",
        "cloud_max_age_s",
        "recovery_translation_speed_mps",
        "octo_options.search_resolution_m",
        "octo_options.surface_closing_radius_m",
        "octo_options.floor_change_penalty",
        "octo_options.max_step_height",
        "octo_options.max_slope",
        "octo_options.max_iterations",
        "octo_options.ground_support",
    }
)


def _parsed_field_env_vars() -> dict[str, set[str]]:
    source = NAVD_CONFIG.read_text(encoding="utf-8")
    env_section = source.split("pub fn parse_args(", 1)[1].split("let mut i = 0usize;", 1)[0]
    mapping: dict[str, set[str]] = {}
    for clause in env_section.split("if let Some(")[1:]:
        names = set(re.findall(r'"([A-Z][A-Z0-9_]+)"', clause))
        for field in re.findall(r"\bcfg\.([a-z0-9_.]+)\s*=", clause):
            mapping.setdefault(field, set()).update(names)
    return mapping


def test_navd_setting_defaults_are_sent_by_the_run_plan() -> None:
    emitted = set(compile_run_plan("nav", "real", robot="unitree/go2").native_process_environment)
    field_envs = _parsed_field_env_vars()
    assert field_envs

    missing_required = sorted(_REQUIRED_SETTINGS_FIELDS - set(field_envs))
    assert not missing_required, f"navd reads no environment variable for: {missing_required}"

    settings_fields = sorted(set(field_envs) - _NON_RUNPLAN_FIELDS)
    assert len(settings_fields) >= len(_REQUIRED_SETTINGS_FIELDS)

    unsent = [field for field in settings_fields if not (field_envs[field] & emitted)]
    assert not unsent, f"the nav RunPlan does not send: {unsent}"
